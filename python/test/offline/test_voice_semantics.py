"""Semantic plans, provider failures and HTTP contract; no model or hardware calls."""
from io import BytesIO
from types import SimpleNamespace
from unittest.mock import Mock, patch
from urllib.error import HTTPError, URLError
import json
import unittest

from phone_mode import PhoneHandler
from voice_semantics import NoRedirect, VoiceError, VoiceSemantics, strict_json, validate_plan


def ready(*commands):
    return {'status': 'ready', 'commands': list(commands), 'question': ''}


def move(value=2000, key='w'):
    return {'kind': 'move', 'key': key, 'value': value}


class VoiceSemanticsTest(unittest.TestCase):
    def setUp(self):
        self.service = VoiceSemantics({'ASTRA_VOICE_API_URL': 'https://model.example/v1/chat/completions',
                                       'ASTRA_VOICE_MODEL': 'text-model', 'ASTRA_VOICE_API_KEY': 'test-secret'})
        self.request = {'requestId': 'voice-1-2', 'text': '帮我慢慢往前开两秒', 'context': '', 'currentSpeed': 40}

    def response(self, plan, finish='stop'):
        response = Mock()
        response.__enter__ = Mock(return_value=response)
        response.__exit__ = Mock(return_value=False)
        response.read.return_value = json.dumps({'choices': [{'finish_reason': finish,
            'message': {'content': json.dumps(plan, ensure_ascii=False)}}]}).encode()
        return response

    def test_canonical_plan_and_clarification(self):
        plan = ready({'kind': 'speed', 'key': '', 'value': 20}, move(),
                     {'kind': 'capture', 'key': '', 'value': 0})
        with patch('voice_semantics.build_opener') as opener:
            opener.return_value.open.return_value = self.response(plan)
            result = self.service.parse(self.request)
            self.assertEqual(result['requestId'], 'voice-1-2')
            self.assertEqual([c['label'] for c in result['commands']], ['速度 20', '前进 2 秒', '截图'])
            args = opener.return_value.open.call_args
            self.assertEqual(args.kwargs['timeout'], 6)
            self.assertEqual(args.args[0].get_header('Authorization'), 'Bearer test-secret')
            body = json.loads(args.args[0].data)
            self.assertEqual(body['response_format'], {'type': 'json_object'})
            self.assertEqual(json.loads(body['messages'][1]['content'])['currentSpeed'], 40)
            question = {'status': 'clarify', 'commands': [], 'question': '请问前进几秒？'}
            opener.return_value.open.return_value = self.response(question)
            self.request.update(text='两秒', context='往前挪一点')
            self.assertEqual(self.service.parse(self.request)['question'], '请问前进几秒？')
            body = json.loads(opener.return_value.open.call_args.args[0].data)
            self.assertEqual(json.loads(body['messages'][1]['content'])['context'], '往前挪一点')

    def test_rejects_untrusted_plan_shapes_and_limits(self):
        invalid = [ready(move(True)), ready(move(2000.0)), ready(move(499)), ready(move(10001)),
                   ready(move(key='up')), ready(dict(move(), value=float('nan'))),
                   ready(dict(move(), script='drive()')), ready(move(), *[move() for _ in range(8)]),
                   ready(*[move(10000) for _ in range(4)]),
                   ready({'kind': 'speed', 'key': '', 'value': 101}),
                   ready({'kind': 'speedStep', 'key': '', 'value': 10}),
                   ready({'kind': 'stop', 'key': '', 'value': 0}, move()),
                   ready({'kind': 'exit', 'key': '', 'value': 0}, move()),
                   ready({'kind': 'capture', 'key': 'w', 'value': 0}),
                   ready({'kind': 'shell', 'key': '', 'value': 0}), ready(None), ready(),
                   {'status': 'clarify', 'commands': [move()], 'question': '几秒？'},
                   {'status': 'clarify', 'commands': [], 'question': ''},
                   dict(ready(move()), extra=True)]
        for plan in invalid:
            with self.subTest(plan=plan), self.assertRaises(ValueError):
                validate_plan(plan)
        with self.assertRaises(ValueError):
            strict_json('{"status":"clarify","status":"ready"}')
        with self.assertRaises(ValueError):
            strict_json('{"value":NaN}')

    def test_named_place_semantic_plans(self):
        plan = ready({'kind': 'navigate', 'key': 'glass_room', 'value': 0},
                     {'kind': 'capture', 'key': '', 'value': 0},
                     {'kind': 'navigate', 'key': 'home', 'value': 0})
        with patch('voice_semantics.build_opener') as opener:
            opener.return_value.open.return_value = self.response(plan)
            self.request.update(text='到玻璃隔间里拍张照片，然后回平常停着的地方')
            result = self.service.parse(self.request)
            self.assertEqual([c['label'] for c in result['commands']], ['前往玻璃房', '截图', '回家'])
        for key in ('unknown', '1.98,5.66'):
            with self.assertRaises(ValueError):
                validate_plan(ready({'kind': 'navigate', 'key': key, 'value': 0}))

    def test_provider_errors_and_truncated_output_are_sanitized(self):
        for error in [URLError('test-secret'), TimeoutError('test-secret'),
                      HTTPError(self.service.url, 401, 'test-secret', {}, None)]:
            with patch('voice_semantics.build_opener') as opener:
                opener.return_value.open.side_effect = error
                with self.assertRaises(VoiceError) as raised:
                    self.service.parse(self.request)
                self.assertEqual(raised.exception.status, 503)
                self.assertNotIn('test-secret', str(raised.exception))
        for response in [self.response(ready(move()), 'length'), self.response(ready(move(key='z')))]:
            with patch('voice_semantics.build_opener') as opener:
                opener.return_value.open.return_value = response
                with self.assertRaises(VoiceError) as raised:
                    self.service.parse(self.request)
                self.assertEqual(raised.exception.code, 'invalid_voice_plan')
        response = self.response(ready(move()))
        response.read.return_value = b' ' * 65537
        with patch('voice_semantics.build_opener') as opener:
            opener.return_value.open.return_value = response
            with self.assertRaises(VoiceError):
                self.service.parse(self.request)

    def test_request_config_and_concurrency_fail_without_network(self):
        with patch('voice_semantics.build_opener') as opener:
            for changes in [{'text': ''}, {'text': '字' * 241}, {'context': '字' * 481},
                            {'currentSpeed': True}, {'currentSpeed': 101}, {'requestId': '../stop'}]:
                with self.subTest(changes=changes), self.assertRaises(VoiceError) as raised:
                    self.service.parse({**self.request, **changes})
                self.assertEqual(raised.exception.status, 400)
            with self.assertRaises(VoiceError) as raised:
                VoiceSemantics({}).parse(self.request)
            self.assertEqual(raised.exception.code, 'voice_not_configured')
            self.service.url = 'http://remote.example/v1/chat/completions'
            with self.assertRaises(VoiceError) as raised:
                self.service.parse(self.request)
            self.assertEqual(raised.exception.code, 'voice_bad_config')
            self.service.url = 'https://model.example/v1/chat/completions'
            self.service.slots.acquire()
            self.service.slots.acquire()
            try:
                with self.assertRaises(VoiceError) as raised:
                    self.service.parse(self.request)
                self.assertEqual(raised.exception.status, 429)
            finally:
                self.service.slots.release()
                self.service.slots.release()
            for text in ['前进一米', '向右转90度', '绕半圈', '一直往前走']:
                result = self.service.parse({**self.request, 'text': text})
                self.assertEqual(result['status'], 'clarify')
                self.assertEqual(result['commands'], [])
            opener.assert_not_called()
        self.assertIsNone(NoRedirect().redirect_request(None, None, 302, '', {}, 'https://other.example'))

    def test_http_route_only_parses_and_preserves_error_contract(self):
        handler = PhoneHandler.__new__(PhoneHandler)
        body = json.dumps(self.request).encode()
        handler.path = '/api/v1/voice/parse'
        handler.headers = {'Content-Length': str(len(body))}
        handler.send_response = Mock()
        handler.send_header = Mock()
        handler.end_headers = Mock()
        result = {'requestId': 'voice-1-2', **validate_plan(ready(move()))}
        handler.server = SimpleNamespace(voice=Mock(), control=Mock(), snapshots=Mock())
        handler.server.voice.parse.return_value = result
        for failure in [None, VoiceError(503, 'voice_not_configured', 'not configured')]:
            handler.rfile, handler.wfile = BytesIO(body), BytesIO()
            handler.server.voice.parse.side_effect = failure
            handler.do_POST()
            response = json.loads(handler.wfile.getvalue())
            if failure is None:
                handler.send_response.assert_called_with(200)
                self.assertEqual(response, {'ok': True, **result})
            else:
                handler.send_response.assert_called_with(503)
                self.assertEqual(response['code'], 'voice_not_configured')
            handler.server.control.submit.assert_not_called()
            handler.server.control.open_session.assert_not_called()
            handler.server.snapshots.request.assert_not_called()


if __name__ == '__main__':
    unittest.main()
