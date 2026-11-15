#!/usr/bin/env python3
"""Offline stdio transport regressions using standard-library child processes."""

import os
import sys
import threading
import time
import unittest
from unittest import mock

_THIS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(_THIS, "..", "src")))

from sweeper_mcp.mcp_client import MCPClient, MCPClientError  # noqa: E402


class MCPTransportTests(unittest.TestCase):
    def client(self, program):
        client = MCPClient(server_cmd=[sys.executable, "-u", "-c", program])
        self.addCleanup(client.close)
        return client

    def requests(self, client, count=3):
        outcomes = [None] * count

        def request(index):
            try:
                outcomes[index] = client.request("pending", timeout=2.0)
            except Exception as exc:
                outcomes[index] = exc

        threads = [threading.Thread(target=request, args=(index,))
                   for index in range(count)]
        for thread in threads:
            thread.start()
        return threads, outcomes

    def wait_pending(self, client, count):
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with client._lock:
                if len(client._pending) == count:
                    return
            time.sleep(0.001)
        self.fail("requests were not registered")

    def assert_disconnected(self, client, threads, outcomes, started):
        for thread in threads:
            thread.join(3.0)
            self.assertFalse(thread.is_alive())
        self.assertLess(time.monotonic() - started, 1.0)
        for outcome in outcomes:
            self.assertIsInstance(outcome, MCPClientError)
            self.assertNotIn("请求超时", str(outcome))
        with client._lock:
            self.assertFalse(client._pending)
        for operation in (lambda: client.request("later", timeout=0.1),
                          lambda: client.notify("later")):
            with self.assertRaises(MCPClientError) as caught:
                operation()
            self.assertNotIn("请求超时", str(caught.exception))

    def test_non_object_and_unhashable_frames_do_not_stop_reader(self):
        frames = ["not-json", "null", "[]", "42", '"text"', "true",
                  '{"id": []}', '{"id": {}}',
                  '{"jsonrpc": "2.0", "id": true, "result": "wrong"}',
                  '{"method": "notification"}']
        client = self.client(
            "import json,sys\n"
            "for line in sys.stdin:\n"
            " request=json.loads(line)\n"
            " for frame in %r: print(frame,flush=True)\n"
            " print(json.dumps({'jsonrpc':'2.0','id':request['id'],'result':'ok'}),flush=True)\n"
            % frames)
        self.assertEqual(client.request("first", timeout=2.0), "ok")
        self.assertEqual(client.request("second", timeout=2.0), "ok")

    def test_invalid_error_and_missing_result_are_protocol_errors(self):
        client = self.client(
            "import json,sys\n"
            "for line in sys.stdin:\n"
            " request=json.loads(line)\n"
            " response={'jsonrpc':'2.0','id':request['id']}\n"
            " if request['method']=='error': response['error']=[]\n"
            " if request['method']=='both': response.update(result={},error={})\n"
            " if request['method']=='good': response['result']='ok'\n"
            " print(json.dumps(response),flush=True)\n")
        for method in ("error", "missing", "both"):
            with self.subTest(method=method):
                with self.assertRaises(MCPClientError) as caught:
                    client.request(method, timeout=1.0)
                self.assertEqual(caught.exception.code, -32600)
        self.assertEqual(client.request("good", timeout=1.0), "ok")

    def test_missing_or_wrong_jsonrpc_version_is_a_protocol_error(self):
        client = self.client(
            "import json,sys\nfor line in sys.stdin:\n"
            " request=json.loads(line)\n"
            " response={'id':request['id'],'result':'invalid'}\n"
            " if request['method']=='wrong': response['jsonrpc']='1.0'\n"
            " print(json.dumps(response),flush=True)\n")
        for method in ("missing", "wrong"):
            with self.subTest(method=method):
                with self.assertRaises(MCPClientError) as caught:
                    client.request(method, timeout=1.0)
                self.assertEqual(caught.exception.code, -32600)

    def test_concurrent_requests_receive_their_out_of_order_responses(self):
        client = self.client(
            "import json,sys\n"
            "requests=[json.loads(sys.stdin.readline()) for _ in range(8)]\n"
            "for request in reversed(requests):\n"
            " print(json.dumps({'jsonrpc':'2.0','id':request['id'],"
            "'result':request['params']['value']}),flush=True)\n")
        outcomes = [None] * 8

        def request(index):
            try:
                outcomes[index] = client.request("echo", {"value": index}, timeout=1.0)
            except Exception as exc:
                outcomes[index] = exc

        threads = [threading.Thread(target=request, args=(index,)) for index in range(8)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(2.0)
            self.assertFalse(thread.is_alive())
        self.assertEqual(outcomes, list(range(8)))

    def test_process_exit_wakes_all_pending_requests(self):
        client = self.client("import sys\nfor _ in range(3): sys.stdin.readline()\n")
        started = time.monotonic()
        threads, outcomes = self.requests(client)
        self.assert_disconnected(client, threads, outcomes, started)

    def test_stdout_eof_wakes_pending_while_child_is_alive(self):
        client = self.client(
            "import os,sys,time\nfor _ in range(3): sys.stdin.readline()\n"
            "os.close(1)\ntime.sleep(10)\n")
        started = time.monotonic()
        threads, outcomes = self.requests(client)
        self.assert_disconnected(client, threads, outcomes, started)
        self.assertIsNone(client._proc.poll())

    def test_decode_failure_wakes_pending_requests(self):
        client = self.client(
            "import sys,time\nfor _ in range(3): sys.stdin.readline()\n"
            "sys.stdout.buffer.write(b'\\xff\\n'); sys.stdout.buffer.flush()\n"
            "time.sleep(10)\n")
        started = time.monotonic()
        threads, outcomes = self.requests(client)
        self.assert_disconnected(client, threads, outcomes, started)

    def test_close_wakes_pending_and_is_idempotent(self):
        client = self.client("import sys\nfor line in sys.stdin: pass\n")
        threads, outcomes = self.requests(client)
        self.wait_pending(client, 3)
        started = time.monotonic()
        client.close()
        client.close()
        self.assert_disconnected(client, threads, outcomes, started)

    def test_final_response_is_delivered_before_eof(self):
        client = self.client(
            "import json,sys\nrequest=json.loads(sys.stdin.readline())\n"
            "print(json.dumps({'jsonrpc':'2.0','id':request['id'],'result':'last'}),flush=True)\n")
        self.assertEqual(client.request("last", timeout=1.0), "last")
        client._reader.join(1.0)
        self.assertFalse(client._reader.is_alive())
        with self.assertRaises(MCPClientError):
            client.request("later", timeout=0.1)

    def test_late_response_cannot_complete_a_different_request(self):
        client = self.client(
            "import json,sys\nfirst=json.loads(sys.stdin.readline())\n"
            "second=json.loads(sys.stdin.readline())\n"
            "for request in (first,second):\n"
            " print(json.dumps({'jsonrpc':'2.0','id':request['id'],'result':request['method']}),flush=True)\n")
        with self.assertRaises(MCPClientError) as caught:
            client.request("expired", timeout=0.05)
        self.assertIn("请求超时", str(caught.exception))
        self.assertEqual(client.request("current", timeout=1.0), "current")
        with client._lock:
            self.assertFalse(client._pending)

    def test_timeout_delivery_race_keeps_completed_response(self):
        client = self.client(
            "import json,sys\nfor line in sys.stdin:\n"
            " request=json.loads(line)\n"
            " print(json.dumps({'jsonrpc':'2.0','id':request['id'],'result':'completed'}),flush=True)\n")
        real_wait = threading.Event.wait

        def response_at_deadline(event, timeout=None):
            self.assertTrue(real_wait(event, timeout))
            return False  # The reader completed after wait's timeout check.

        with mock.patch.object(threading.Event, "wait", response_at_deadline):
            self.assertEqual(client.request("race", timeout=1.0), "completed")

    def test_write_failure_wakes_other_pending_requests(self):
        client = self.client("import sys\nfor line in sys.stdin: pass\n")
        threads, outcomes = self.requests(client)
        self.wait_pending(client, 3)
        started = time.monotonic()
        with mock.patch.object(client._proc.stdin, "write",
                               side_effect=BrokenPipeError("test pipe closed")):
            with self.assertRaises(MCPClientError):
                client.notify("trigger_write_failure")
        self.assert_disconnected(client, threads, outcomes, started)

    def test_serialization_error_does_not_leave_pending_request(self):
        client = self.client("import sys\nfor line in sys.stdin: pass\n")
        with self.assertRaises(TypeError):
            client.request("invalid_params", {"unsupported": object()})
        with client._lock:
            self.assertFalse(client._pending)


if __name__ == "__main__":
    unittest.main(verbosity=2)
