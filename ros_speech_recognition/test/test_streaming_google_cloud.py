#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Tests of GoogleCloudStreamingRecognizer (engine GoogleCloudStream) with a
fake Google streaming client: no network, no credentials, and no
google-cloud-speech package are needed.

The responses are those of a session where Google keeps one utterance
unfinalized across short pauses, extends its hypothesis, splits it into a
stable and an unstable result, and finalizes it late. Each Result must carry
only the words not given by a Result before, once, and the Interim the words
of the coming Result, never a fragment of the hypothesis.
"""

import os
import queue
import sys
import types
import unittest

try:
    from unittest import mock
except ImportError:  # python2 has no unittest.mock; this test is for python3
    mock = None

import numpy as np


def load_streaming_google_cloud():
    """streaming_google_cloud of the package (ROS 1: in the devel or install
    space, where rostest runs this test), or the file next to this test when
    the package cannot be imported (its __init__.py needs ROS)"""
    try:
        from ros_speech_recognition import streaming_google_cloud as module
        return module
    except ImportError:
        pass
    import importlib.util
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                        'src', 'ros_speech_recognition', 'streaming_google_cloud.py')
    spec = importlib.util.spec_from_file_location('streaming_google_cloud', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


streaming_google_cloud = load_streaming_google_cloud()


def response(*results):
    """A StreamingRecognizeResponse of (transcript, is_final) pairs."""
    return types.SimpleNamespace(results=[
        types.SimpleNamespace(is_final=is_final,
                              alternatives=[types.SimpleNamespace(transcript=text)])
        for text, is_final in results])


class FakeClient(object):
    """SpeechClient whose streaming_recognize() yields the responses the test
    puts into self.responses, one at a time."""

    def __init__(self):
        self.responses = queue.Queue()

    def streaming_recognize(self, config, requests):
        def gen():
            while True:
                item = self.responses.get()
                if item is None:
                    self.responses.task_done()
                    return
                yield item
                # the stream thread asks for the next response only after it
                # has handled this one
                self.responses.task_done()
        return gen()


class FakeClock(object):

    def __init__(self):
        self.now = 1000.0

    def time(self):
        return self.now


def fake_google_modules(client):
    speech = types.ModuleType('google.cloud.speech_v1')
    speech.SpeechClient = lambda: client
    speech.RecognitionConfig = mock.MagicMock()
    speech.StreamingRecognitionConfig = mock.MagicMock()
    speech.StreamingRecognizeRequest = mock.MagicMock()
    exceptions = types.ModuleType('google.api_core.exceptions')
    for name in ('Unauthenticated', 'PermissionDenied', 'InvalidArgument', 'NotFound'):
        setattr(exceptions, name, type(name, (Exception,), {}))
    google = types.ModuleType('google')
    cloud = types.ModuleType('google.cloud')
    api_core = types.ModuleType('google.api_core')
    google.cloud, google.api_core = cloud, api_core
    cloud.speech_v1, api_core.exceptions = speech, exceptions
    return {'google': google, 'google.cloud': cloud, 'google.cloud.speech_v1': speech,
            'google.api_core': api_core, 'google.api_core.exceptions': exceptions}


@unittest.skipIf(mock is None, 'GoogleCloudStream needs python3')
class TestGoogleCloudStreamingRecognizer(unittest.TestCase):

    def setUp(self):
        self.client = FakeClient()
        self.clock = FakeClock()
        self._time = streaming_google_cloud.time
        streaming_google_cloud.time = self.clock
        with mock.patch.dict(sys.modules, fake_google_modules(self.client)):
            self.rec = streaming_google_cloud.GoogleCloudStreamingRecognizer(
                language_code='ja-JP', endpoint_stable_s=1.0)
        self.results = []
        self.interims = []
        self.tick(0.1)  # the first audio opens the stream

    def tearDown(self):
        self.client.responses.put(None)
        self.rec.stop_stream()
        streaming_google_cloud.time = self._time

    def tick(self, dt):
        """100 ms of audio and the handling of _streaming_loop() of the node"""
        self.clock.now += dt
        self.rec.accept_waveform(16000, np.zeros(1600, dtype=np.float32))
        if self.rec.is_endpoint(None):
            text = self.rec.get_result(None)
            self.rec.reset(None)
            if text and text.strip():
                self.results.append(text)
        else:
            interim = self.rec.get_result(None)
            if interim:
                self.interims.append(interim)

    def receive(self, *results):
        self.client.responses.put(response(*results))
        self.client.responses.join()

    def test_unfinalized_utterance(self):
        # one hypothesis split into a stable and an unstable result
        self.receive(('こんにちは', False), (' 今日はいい天気ですね。', False))
        self.tick(0.1)
        self.assertEqual(self.interims[-1], 'こんにちは 今日はいい天気ですね。')
        # a pause: the stability timer ends the phrase
        self.tick(1.1)
        self.assertEqual(self.results, ['こんにちは 今日はいい天気ですね。'])

        # Google goes on with the same utterance (and drops the period it had
        # put at the end of the given words)
        self.receive(('こんにちは', False), (' 今日はいい天気ですね 散歩に行きましょう。', False))
        self.tick(0.1)
        self.assertEqual(self.interims[-1], '散歩に行きましょう。')
        self.tick(1.1)
        self.assertEqual(self.results[-1], '散歩に行きましょう。')

        # Google rewrites a word given: the phrase is given again from its start
        self.receive(('こんにちは 今日はいい天気ですね 散歩に行こうか？', False))
        self.tick(1.1)
        self.assertEqual(self.results[-1], '散歩に行こうか？')

        # the late is_final of the utterance has no word not given yet
        self.receive(('こんにちは 今日はいい天気ですね 散歩に行こうか？', True))
        self.tick(1.1)
        self.tick(1.1)
        self.assertEqual(self.results, ['こんにちは 今日はいい天気ですね。',
                                        '散歩に行きましょう。',
                                        '散歩に行こうか？'])

        # the next utterance starts afresh
        self.receive(('公園まで歩こう！', False))
        self.tick(0.1)
        self.assertEqual(self.interims[-1], '公園まで歩こう！')
        self.tick(1.1)
        # its is_final gives the rest at once, without waiting for the timer
        self.receive(('公園まで歩こう！ 楽しみだね。', True))
        self.tick(0.1)
        self.assertEqual(self.results, ['こんにちは 今日はいい天気ですね。',
                                        '散歩に行きましょう。',
                                        '散歩に行こうか？',
                                        '公園まで歩こう！',
                                        '楽しみだね。'])

    def test_punctuation_of_the_tail(self):
        # Google drops the period it had put at the end of the given words
        self.receive(('今日は。', False))
        self.tick(1.1)
        self.receive(('今日は いい天気', False))
        self.tick(1.1)
        self.assertEqual(self.results, ['今日は。', 'いい天気'])

    def test_final_without_timer(self):
        # an utterance which Google finalizes before the timer ends it
        self.receive(('こんにちは', False))
        self.tick(0.3)
        self.receive(('こんにちは。', True))
        self.tick(0.1)
        self.tick(1.1)
        self.assertEqual(self.results, ['こんにちは。'])


if __name__ == '__main__':
    # rostest (ROS 1) runs this file with --gtest_output for its results
    if any(arg.startswith('--gtest_output') for arg in sys.argv):
        import rostest
        rostest.rosrun('ros_speech_recognition', 'test_streaming_google_cloud',
                       TestGoogleCloudStreamingRecognizer)
    else:
        unittest.main()
