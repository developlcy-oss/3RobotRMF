import http.client
import io
import json
import threading
import unittest
from http.server import ThreadingHTTPServer

from monitor import Handler, MAX_POST_BYTES, check_post, read_json_object


class FakeMonitor:
    def __init__(self):
        self.port = 0
        self.arena = {'ok': True}
        self.calls = []
        self.reject = False

    def snapshot(self):
        return {'control': {'enabled': True}}

    def rebase(self):
        return {'verdict': 'PASS'}

    def control_command(self, kind, data):
        self.calls.append((kind, data))
        if self.reject:
            return 409, {'ok': False, 'message': '지금은 이동할 수 없습니다.'}
        return 200, {'ok': True, 'message': '명령을 전달했습니다.'}


class CheckPostTest(unittest.TestCase):
    def setUp(self):
        self.port = 18080
        self.base = {
            'Host': f'127.0.0.1:{self.port}',
            'Origin': f'http://127.0.0.1:{self.port}',
            'X-Formation': '1',
        }

    def test_valid_headers(self):
        self.assertIsNone(check_post(self.base, self.port, True))
        local = dict(self.base, Host=f'localhost:{self.port}',
                     Origin=f'http://localhost:{self.port}')
        self.assertIsNone(check_post(local, self.port, True))
        no_token = {'Host': f'127.0.0.1:{self.port}'}
        self.assertIsNone(check_post(no_token, self.port, False))

    def test_bad_host(self):
        bad = dict(self.base, Host='other.example:18080')
        self.assertIsNotNone(check_post(bad, self.port, True))
        wrong_port = dict(self.base, Host='127.0.0.1:9999',
                          Origin='http://127.0.0.1:9999')
        self.assertIsNotNone(check_post(wrong_port, self.port, True))

    def test_token_required(self):
        no_token = dict(self.base)
        del no_token['X-Formation']
        self.assertIsNotNone(check_post(no_token, self.port, True))
        no_origin = dict(self.base)
        del no_origin['Origin']
        self.assertIsNotNone(check_post(no_origin, self.port, True))

    def test_bad_origin_even_without_token(self):
        bad = dict(self.base, Origin='http://evil.example')
        self.assertIsNotNone(check_post(bad, self.port, False))


class ReadJsonObjectTest(unittest.TestCase):
    def read(self, body, length=None):
        n = len(body) if length is None else length
        return read_json_object(io.BytesIO(body), {'Content-Length': str(n)})

    def test_valid_object_and_empty(self):
        data, err = self.read(b'{"robot": "waffle1"}')
        self.assertIsNone(err)
        self.assertEqual(data, {'robot': 'waffle1'})
        data, err = self.read(b'')
        self.assertIsNone(err)
        self.assertEqual(data, {})

    def test_rejects_bad_json_and_non_object(self):
        for body in (b'{', b'[1, 2]', b'"text"'):
            with self.subTest(body=body):
                data, err = self.read(body)
                self.assertIsNone(data)
                self.assertIsNotNone(err)

    def test_rejects_bad_length(self):
        for length in (-1, MAX_POST_BYTES + 1):
            data, err = self.read(b'{}', length)
            self.assertIsNone(data)
            self.assertIsNotNone(err)
        data, err = read_json_object(io.BytesIO(b'{}'), {'Content-Length': 'abc'})
        self.assertIsNone(data)
        self.assertIsNotNone(err)


class HandlerHttpTest(unittest.TestCase):
    def setUp(self):
        self.fake = FakeMonitor()
        self.old_monitor = Handler.monitor
        Handler.monitor = self.fake
        self.server = ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.port = self.server.server_address[1]
        self.fake.port = self.port
        self.thread = threading.Thread(
            target=self.server.serve_forever, kwargs={'poll_interval': 0.05},
            daemon=True)
        self.thread.start()

    def tearDown(self):
        try:
            self.server.shutdown()
            self.server.server_close()
            self.thread.join(timeout=2)
        finally:
            Handler.monitor = self.old_monitor

    def post(self, path, obj=None, token=True, origin='same', content_type='application/json', raw=None):
        body = raw if raw is not None else json.dumps({} if obj is None else obj).encode('utf-8')
        headers = {'Content-Type': content_type}
        if origin == 'same':
            headers['Origin'] = f'http://127.0.0.1:{self.port}'
        elif origin is not None:
            headers['Origin'] = origin
        if token:
            headers['X-Formation'] = '1'
        conn = http.client.HTTPConnection('127.0.0.1', self.port, timeout=3)
        try:
            conn.request('POST', path, body=body, headers=headers)
            resp = conn.getresponse()
            text = resp.read().decode('utf-8')
            if resp.getheader('Content-Type', '').startswith('application/json'):
                return resp.status, json.loads(text)
            return resp.status, text
        finally:
            conn.close()

    def test_move_and_stop(self):
        code, body = self.post('/api/control/move', {'robot': 'waffle1', 'place': 'goal2'})
        self.assertEqual(code, 200)
        self.assertTrue(body['ok'])
        code, body = self.post('/api/control/stop')
        self.assertEqual(code, 200)
        self.assertTrue(body['ok'])
        self.assertEqual(self.fake.calls, [
            ('move', {'robot': 'waffle1', 'place': 'goal2'}),
            ('stop', {}),
        ])

    def test_rejected_returns_409(self):
        self.fake.reject = True
        code, body = self.post('/api/control/move', {'robot': 'waffle1', 'place': 'goal2'})
        self.assertEqual(code, 409)
        self.assertFalse(body['ok'])
        self.assertEqual(body['message'], '지금은 이동할 수 없습니다.')

    def test_missing_token_returns_403(self):
        code, body = self.post('/api/control/move', {'robot': 'waffle1', 'place': 'goal2'}, token=False)
        self.assertEqual(code, 403)
        self.assertFalse(body['ok'])
        self.assertEqual(self.fake.calls, [])
        code, _ = self.post('/api/control/stop', token=False)
        self.assertEqual(code, 403)
        self.assertEqual(self.fake.calls, [])

    def test_other_origin_returns_403(self):
        for origin in ('http://evil.example', f'http://localhost:{self.port}'):
            with self.subTest(origin=origin):
                code, body = self.post('/api/control/stop', origin=origin)
                self.assertEqual(code, 403)
                self.assertFalse(body['ok'])
        self.assertEqual(self.fake.calls, [])

    def test_bad_content_type_and_body_return_400(self):
        code, _ = self.post('/api/control/stop', content_type='text/plain')
        self.assertEqual(code, 400)
        code, _ = self.post('/api/control/stop', raw=b'{')
        self.assertEqual(code, 400)
        self.assertEqual(self.fake.calls, [])


if __name__ == '__main__':
    unittest.main()
