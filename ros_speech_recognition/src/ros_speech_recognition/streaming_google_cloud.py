# -*- coding: utf-8 -*-
import queue
import threading
import time

import numpy as np

# the end of a phrase: spaces (Google puts them between the phrases of
# Japanese too) and punctuation
_BOUNDARY = u" \u3000\t\n\u3001\u3002\uff0c\uff0e,.!?\uff01\uff1f"


def _new_part(text, given):
    """The part of the hypothesis TEXT of an utterance after GIVEN, the part
    of the same utterance already given by a Result. Google may rewrite the end
    of GIVEN later (its punctuation, or a word): when only the punctuation and
    spaces differ, the rest is after it; when a word differs, the rest starts
    at the phrase boundary (space or punctuation) before the difference, so the
    rewritten phrase is given again; with no such boundary, all of TEXT."""
    if not given:
        return text
    if text.startswith(given):
        rest = text[len(given):]
    else:
        common = 0
        for a, b in zip(text, given):
            if a != b:
                break
            common += 1
        if common >= len(given.rstrip(_BOUNDARY)):
            rest = text[common:]
        else:
            boundary = max(text.rfind(c, 0, common) for c in _BOUNDARY)
            if boundary < 0:
                return text
            rest = text[boundary + 1:]
    return rest.lstrip(_BOUNDARY)


class GoogleCloudStreamingRecognizer(object):

    def __init__(self, sample_rate=16000, language_code="ja-JP", model="",
                 endpoint_stable_s=1.0, logwarn=None):
        from google.api_core import exceptions as gexc
        from google.cloud import speech_v1 as speech
        self._speech = speech
        # called with a message when the gRPC stream fails (e.g. ros_compat.logwarn)
        self._logwarn = logwarn
        # errors that reconnecting cannot fix (bad credential, API disabled,
        # bad config): the stream is not restarted after one of them
        self._permanent_errors = (gexc.Unauthenticated, gexc.PermissionDenied,
                                  gexc.InvalidArgument, gexc.NotFound)
        self.fatal_error = None
        self._client = speech.SpeechClient()
        self._sample_rate = sample_rate
        self._endpoint_stable_s = endpoint_stable_s

        cfg_kwargs = dict(
            encoding=speech.RecognitionConfig.AudioEncoding.LINEAR16,
            sample_rate_hertz=sample_rate,
            language_code=language_code,
            max_alternatives=1,
            enable_automatic_punctuation=True,
        )
        if model:
            cfg_kwargs["model"] = model
        self._config = speech.RecognitionConfig(**cfg_kwargs)
        self._streaming_config = speech.StreamingRecognitionConfig(
            config=self._config,
            interim_results=True,
        )
        self._lock = threading.Lock()
        self._init_stream_state()

    def _init_stream_state(self):
        self._audio_q = queue.Queue()
        # the hypothesis of the utterance which Google has not finalized yet,
        # and its part given by Results: with short pauses, Google keeps one
        # utterance and extends it, while the stability timer ends phrases in it
        self._latest_text = ""
        self._given_text = ""
        # the rest of an utterance which Google finalized, not given yet
        self._final_rest = None
        self._endpoint = False
        self._last_text_change = time.time()
        self._stop_evt = threading.Event()
        self._thread = None

    def _start_stream(self):
        self._init_stream_state()
        self._thread = threading.Thread(target=self._stream_thread, daemon=True)
        self._thread.start()

    def stop_stream(self):
        """Close the gRPC session. Next accept_waveform() lazily restarts."""
        with self._lock:
            self._stop_evt.set()
        try:
            self._audio_q.put_nowait(None)
        except Exception:
            pass
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def _audio_gen(self):
        while not self._stop_evt.is_set():
            try:
                chunk = self._audio_q.get(timeout=0.5)
            except queue.Empty:
                continue
            if chunk is None:
                return
            yield self._speech.StreamingRecognizeRequest(audio_content=chunk)

    def _stream_thread(self):
        try:
            responses = self._client.streaming_recognize(
                self._streaming_config, self._audio_gen())
            for response in responses:
                if self._stop_evt.is_set():
                    break
                # Google splits one hypothesis into results of different
                # stabilities, e.g. a stable "俺に答えられるかな" and an unstable
                # " と思ってた。": the hypothesis is all of them, not the last
                results = [r for r in response.results if r.alternatives]
                if not results:
                    continue
                final = "".join(r.alternatives[0].transcript for r in results if r.is_final)
                text = "".join(r.alternatives[0].transcript for r in results if not r.is_final)
                with self._lock:
                    if final.strip():
                        # the end of the utterance: its rest at once, and the
                        # next utterance starts afresh
                        rest = _new_part(final, self._given_text)
                        if rest.strip():
                            self._final_rest = (rest if self._final_rest is None
                                                else self._final_rest + " " + rest)
                            self._endpoint = True
                        self._given_text = ""
                        self._latest_text = text
                        self._last_text_change = time.time()
                    elif text != self._latest_text:
                        self._latest_text = text
                        self._last_text_change = time.time()
        except Exception as e:
            if self._stop_evt.is_set():
                return  # closed by stop_stream()
            if isinstance(e, self._permanent_errors):
                # accept_waveform() raises this instead of reconnecting
                self.fatal_error = e
                return
            # 305s session limit / network glitches — restart lazily on the
            # next accept_waveform().
            if self._logwarn is not None:
                self._logwarn("GoogleCloudStream stream closed, reconnecting: {}: {}"
                              .format(type(e).__name__, e))

    def create_stream(self):
        self._start_stream()
        return self

    def accept_waveform(self, sample_rate, arr_float32):
        if self.fatal_error is not None:
            raise RuntimeError("GoogleCloudStream failed: {}: {}".format(
                type(self.fatal_error).__name__, self.fatal_error))
        if self._thread is None or not self._thread.is_alive():
            self._start_stream()
        pcm = (np.clip(arr_float32, -1, 1) * 32767).astype(np.int16).tobytes()
        self._audio_q.put(pcm)

        with self._lock:
            if (self._final_rest is None
                    and _new_part(self._latest_text, self._given_text).strip()
                    and (time.time() - self._last_text_change) >= self._endpoint_stable_s):
                self._endpoint = True

    def is_ready(self, stream): return False
    def decode_stream(self, stream): pass
    def decode_streams(self, streams): pass

    def get_result(self, stream):
        """The words not given by a Result yet: the rest of a finalized
        utterance, or the new part of the current hypothesis"""
        with self._lock:
            if self._final_rest is not None:
                return self._final_rest
            return _new_part(self._latest_text, self._given_text)

    def is_endpoint(self, stream):
        with self._lock:
            return self._endpoint

    def reset(self, stream):
        # Don't tear the gRPC stream down between utterances. Mark the words
        # of the Result as given, so that the later hypotheses of the same
        # utterance give only the words after them.
        with self._lock:
            if self._final_rest is not None:
                self._final_rest = None
            else:
                self._given_text = self._latest_text
            self._endpoint = False
            self._last_text_change = time.time()

