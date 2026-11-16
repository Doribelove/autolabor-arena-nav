#!/usr/bin/env python3
"""Exercise tools/call result handling over a real, offline stdio subprocess."""

import json
import os
import sys
import unittest

_THIS = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.abspath(os.path.join(_THIS, "..", "src")))

from sweeper_mcp.mcp_client import MCPClient, MCPClientError  # noqa: E402


class MCPToolResultTests(unittest.TestCase):
    def client(self, response):
        program = (
            "import json,sys\n"
            "response=json.loads(%r)\n"
            "for line in sys.stdin:\n"
            " request=json.loads(line)\n"
            " assert request['method']=='tools/call'\n"
            " frame={'jsonrpc':'2.0','id':request['id']}\n"
            " frame.update(response)\n"
            " print(json.dumps(frame,ensure_ascii=False),flush=True)\n"
        ) % json.dumps(response, ensure_ascii=False)
        client = MCPClient(server_cmd=[sys.executable, "-u", "-c", program])
        self.addCleanup(client.close)
        return client

    def call(self, result):
        return self.client({"result": result}).call_tool("read_status", timeout=2.0)

    def test_single_text_block_is_unchanged(self):
        text = '  {"state": "完成", "count": 2}\n'
        self.assertEqual(
            self.call({"content": [{"type": "text", "text": text}]}),
            {"text": text, "is_error": False},
        )

    def test_all_text_blocks_keep_order_and_whitespace(self):
        blocks = ["First detail\n", "  第二条  ", "", "Last detail"]
        self.assertEqual(
            self.call({"content": [{"type": "text", "text": text}
                                    for text in blocks]}),
            {"text": "First detail\n\n  第二条  \n\nLast detail", "is_error": False},
        )

    def test_non_text_blocks_do_not_hide_later_text(self):
        content = [
            {"type": "image", "data": "AA==", "mimeType": "image/png"},
            {"type": "text", "text": "Image description"},
            {"type": "audio", "data": "AA==", "mimeType": "audio/wav"},
            {"type": "resource_link", "uri": "file:///example.txt", "name": "example"},
            {"type": "resource", "resource": {
                "uri": "file:///example.txt", "text": "Embedded resource text"}},
            {"type": "text", "text": "Final detail"},
        ]
        self.assertEqual(
            self.call({"content": content}),
            {"text": "Image description\nFinal detail", "is_error": False},
        )

    def test_empty_content_returns_empty_text(self):
        self.assertEqual(self.call({"content": []}), {"text": "", "is_error": False})

    def test_non_text_only_result_returns_empty_text(self):
        self.assertEqual(
            self.call({"content": [{"type": "image", "data": "AA==",
                                    "mimeType": "image/png"}]}),
            {"text": "", "is_error": False},
        )

    def test_structured_content_does_not_replace_text(self):
        self.assertEqual(
            self.call({"content": [{"type": "text", "text": "Visible result"}],
                       "structuredContent": {"state": "structured"}}),
            {"text": "Visible result", "is_error": False},
        )

    def test_tool_error_retains_all_diagnostic_text(self):
        self.assertEqual(
            self.call({"content": [
                {"type": "image", "data": "AA==", "mimeType": "image/png"},
                {"type": "text", "text": "Operation failed"},
                {"type": "text", "text": "Retry after correcting the input"},
            ], "isError": True}),
            {"text": "Operation failed\nRetry after correcting the input", "is_error": True},
        )

    def test_tool_error_without_text_keeps_error_flag(self):
        self.assertEqual(
            self.call({"content": [], "isError": True}),
            {"text": "", "is_error": True},
        )

    def test_protocol_error_keeps_code_message_and_data(self):
        client = self.client({"error": {"code": -32602, "message": "Unknown tool",
                                        "data": {"name": "missing"}}})
        with self.assertRaises(MCPClientError) as caught:
            client.call_tool("missing", timeout=2.0)
        self.assertEqual(caught.exception.code, -32602)
        self.assertEqual(caught.exception.message, "Unknown tool")
        self.assertEqual(caught.exception.data, {"name": "missing"})

    def test_malformed_tool_results_raise_protocol_error(self):
        results = [
            None, [], "not an object", {}, {"content": None},
            {"content": "not an array"}, {"content": {}},
            {"content": [None]}, {"content": [{}]},
            {"content": [{"type": "text"}]},
            {"content": [{"type": "text", "text": 42}]},
            {"content": [{"type": "text", "text": "valid first"},
                         {"type": "text", "text": None}]},
            {"content": [], "isError": "false"},
        ]
        for result in results:
            with self.subTest(result=result):
                with self.assertRaises(MCPClientError) as caught:
                    self.call(result)
                self.assertEqual(caught.exception.code, -32600)


if __name__ == "__main__":
    unittest.main(verbosity=2)
