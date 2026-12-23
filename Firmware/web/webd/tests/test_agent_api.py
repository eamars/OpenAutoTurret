"""ADR-009: the API an AI agent meets.

Two kinds of check. Drift: the command table against controld's gate, every route against the index,
every state key against the schema; each fails when something exists and is not described. Behaviour:
the doors, the one error body, nothing dropped in silence, and a command's verdict in its reply.
"""
from __future__ import annotations

import json
import os
import re
import tempfile
import time
import unittest

from fastapi.routing import APIRoute
from fastapi.testclient import TestClient

from .. import agent_api
from .. import app as app_module
from ..app import create_app
from ..config import WebConfig
from ..controld_client import ControldClient
from ..fake_controld import FakeControld
from ..protocol import ResponseMessage, Telemetry

GATE = os.path.join(os.path.dirname(__file__), "..", "..", "..", "control", "src", "web",
                    "command_validation.hpp")


class Drift(unittest.TestCase):
    def test_the_command_table_is_the_gates_list(self):
        with open(GATE, encoding="utf-8") as handle:
            gate = set(re.findall(r'command == "([a-z_]+)"', handle.read()))
        self.assertTrue(gate, "no command names read from the gate")
        self.assertEqual(sorted(gate - agent_api.COMMAND_NAMES), [], "commands the schema does not describe")
        self.assertEqual(sorted(agent_api.COMMAND_NAMES - gate), [], "described commands the gate does not know")

    def test_every_state_line_names_a_real_field(self):
        fields = set(Telemetry.__dataclass_fields__)
        self.assertEqual(sorted(set(agent_api.STATE_ABOUT) - fields), [])
        self.assertEqual(sorted(set(agent_api.STATE_ALWAYS) - fields - set(agent_api.STATE_ADDED)), [])

    def test_the_guide_is_short_and_opens_with_what_must_be_done(self):
        guide = agent_api.load_guide()
        self.assertLess(len(guide.encode()), 6 * 1024)
        self.assertLess(guide.index("## Must do"), 1024, "the must-do list belongs at the top")
        # Every command the guide names is a real one.
        named = set(re.findall(r"`([a-z]+_[a-z_]+)`", guide))
        commands = {n for n in named if not n.endswith(("_rad", "_c", "_ms")) and n in agent_api.COMMAND_NAMES}
        groups = {c["group"] for c in agent_api.COMMANDS}
        unknown = {n for n in named - commands - groups
                   if n not in Telemetry.__dataclass_fields__ and n not in agent_api.STATE_ADDED}
        self.assertEqual(sorted(unknown), [], "names in the guide that are neither a command nor a field")


class AgentApi(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory(prefix="ota_webd_agent_")
        self.sock = os.path.join(self._tmp.name, "controld.sock")
        self.fake = FakeControld(self.sock, telemetry_hz=50.0)
        self.fake.start()
        self.client = ControldClient(self.sock, reconnect_interval=0.05)
        self.app = create_app(self.client, WebConfig(host="127.0.0.1", port=0, socket_path=self.sock))
        self.tc = TestClient(self.app)
        self.tc.__enter__()
        deadline = time.time() + 4.0
        while time.time() < deadline and self.tc.get("/api/state").status_code != 200:
            time.sleep(0.02)

    def tearDown(self) -> None:
        try:
            self.tc.__exit__(None, None, None)
        finally:
            self.client.stop()
            self.fake.stop()
            self._tmp.cleanup()

    def assertError(self, r, status, code):
        self.assertEqual(r.status_code, status, r.text)
        body = r.json()["error"]
        self.assertEqual(body["code"], code, r.text)
        self.assertTrue(body["message"])
        self.assertTrue(body["see"].startswith("/api"))
        return body

    # -- the doors --------------------------------------------------------------------------------

    def test_a_plain_client_at_the_root_is_pointed_at_the_guide(self):
        r = self.tc.get("/", headers={"Accept": "*/*"})
        self.assertEqual(r.headers["content-type"].split(";")[0], "text/plain")
        self.assertIn("GET /api/agent", r.text)
        self.assertLess(len(r.content), 400)

    def test_the_hud_links_the_three_documents(self):
        html = self.tc.get("/", headers={"Accept": "text/html"}).text
        head = html[:html.index("</head>")]
        for href in ('href="/api"', 'href="/api/schema"', 'href="/api/agent"'):
            self.assertIn(href, head)
        self.assertIn('<noscript><p>AI agents: read', html)

    def test_the_guide_is_served_at_both_doors(self):
        for path in ("/api/agent", "/llms.txt"):
            r = self.tc.get(path)
            self.assertEqual(r.status_code, 200)
            self.assertTrue(r.headers["content-type"].startswith("text/markdown"))
            self.assertIn("## Must do", r.text)

    def test_the_index_lists_every_route_with_a_line(self):
        index = self.tc.get("/api").json()
        listed = {p["path"] for p in index["paths"]}
        for route in self.app.routes:
            if isinstance(route, APIRoute):
                self.assertTrue(route.summary, f"{route.path} has no one-line summary")
                self.assertIn(route.path, listed)
        self.assertIn("/ws", listed)
        self.assertNotIn("/openapi.json", listed)
        self.assertEqual(self.tc.get("/openapi.json").status_code, 404, "one description, not two")

    def test_a_wrong_guess_answers_with_the_way_in(self):
        body = self.assertError(self.tc.get("/api/v1"), 404, "not_found")
        self.assertEqual(body["see"], "/api")

    def test_a_get_of_an_action_answers_with_its_usage(self):
        r = self.tc.get("/api/command")
        self.assertEqual(r.status_code, 200)
        usage = r.json()["usage"]
        self.assertEqual(usage["method"], "POST")
        self.assertEqual([f["name"] for f in usage["body"]], ["command", "arg"])
        self.assertIn("example", usage)

    # -- the schema --------------------------------------------------------------------------------

    def test_the_schema_reads_whole_or_in_part(self):
        whole = self.tc.get("/api/schema")
        self.assertLess(len(whole.content), 48 * 1024)
        part = self.tc.get("/api/schema", params={"path": "/api/command"}).json()
        self.assertEqual({c["name"] for c in part["commands"]}, agent_api.COMMAND_NAMES)
        self.assertEqual(part["query"][0]["name"], "wait")
        self.assertError(self.tc.get("/api/schema", params={"path": "/api/nope"}), 400, "unknown_path")

    def test_every_state_key_is_in_the_schema(self):
        fields = self.tc.get("/api/schema", params={"path": "/api/state"}).json()["fields"]
        state = self.tc.get("/api/state").json()
        self.assertEqual(sorted(set(state) - set(fields)), [], "state keys the schema does not describe")

    # -- silence -----------------------------------------------------------------------------------

    def test_an_unknown_query_name_is_refused(self):
        body = self.assertError(self.tc.get("/api/state", params={"feilds": "phase"}), 400, "unknown_parameter")
        self.assertEqual(body["field"], "feilds")
        self.assertEqual(body["choices"], ["fields"])

    def test_the_pages_cache_breaker_is_a_declared_parameter(self):
        r = self.tc.get("/api/video", params={"camera": "wide", "t": "123"})
        self.assertNotEqual(r.json()["error"]["code"], "unknown_parameter")

    def test_an_unknown_body_field_is_refused(self):
        body = self.assertError(self.tc.post("/api/command", json={"command": "hold", "args": "x"}),
                                400, "unknown_field")
        self.assertEqual(body["field"], "args")

    def test_an_unknown_command_never_reaches_controld(self):
        seen = []
        self.fake.set_command_handler(lambda c, a: seen.append(c) or ResponseMessage(c, ok=True, verdict="submitted"))
        self.assertError(self.tc.post("/api/command", json={"command": "fly"}), 400, "unknown_command")
        self.assertEqual(seen, [])

    # -- reading in part ---------------------------------------------------------------------------

    def test_state_in_part_keeps_what_says_whether_to_believe_it(self):
        body = self.tc.get("/api/state", params={"fields": "phase,operating_mode"}).json()
        self.assertEqual(list(body), list(agent_api.STATE_ALWAYS) + ["phase", "operating_mode"])
        self.assertError(self.tc.get("/api/state", params={"fields": "phase,nope"}), 400, "unknown_field")

    # -- a command's verdict -----------------------------------------------------------------------

    def test_without_wait_the_reply_says_where_the_verdict_will_be(self):
        r = self.tc.post("/api/command", json={"command": "hold"})
        self.assertEqual(r.status_code, 200)
        self.assertIsNone(r.json()["ack"])
        self.assertIn("cmd_ack_", r.json()["ack_in"])

    def test_wait_returns_controlds_verdict_and_a_refusal_is_409(self):
        def handler(command, arg):
            self.fake.set_telemetry(cmd_ack_command=command, cmd_ack_seq=7, cmd_ack_accepted=0,
                                    cmd_ack_reason="not homed (position validity unknown)")
            return ResponseMessage(command, ok=True, verdict="submitted")
        self.fake.set_command_handler(handler)
        r = self.tc.post("/api/command", params={"wait": 2}, json={"command": "set_mode", "arg": "AUTO_ROAM"})
        body = self.assertError(r, 409, "refused")
        self.assertIn("not homed", body["message"])
        self.assertEqual(r.json()["ack"]["seq"], 7)
        self.assertFalse(r.json()["ok"])

    def test_wait_returns_an_accepted_verdict(self):
        def handler(command, arg):
            self.fake.set_telemetry(cmd_ack_command=command, cmd_ack_seq=3, cmd_ack_accepted=1,
                                    cmd_ack_reason="mode MANUAL")
            return ResponseMessage(command, ok=True, verdict="submitted")
        self.fake.set_command_handler(handler)
        r = self.tc.post("/api/command?wait=2", json={"command": "hold"})
        self.assertEqual(r.status_code, 200, r.text)
        self.assertTrue(r.json()["ack"]["accepted"])

    def test_a_wait_too_long_is_refused_with_its_bounds(self):
        body = self.assertError(self.tc.post("/api/command?wait=60", json={"command": "hold"}), 400, "invalid")
        self.assertEqual(body["field"], "wait")

    def test_select_target_by_label_where_perception_owns_the_selection(self):
        self.fake.set_telemetry(perception_native=True, perception_session_uuid="11:22",
                                perception_track_set_sequence=9,
                                tracks=[{"uuid": "5:6", "display_index": 3, "label": "Person #3"}])
        deadline = time.time() + 2.0
        while time.time() < deadline and not self.client.latest_telemetry().perception_native:
            time.sleep(0.02)
        sent = []

        def fake_selection(path, body):
            sent.append(body)
            return {"accepted": True, "reason": "SELECTED"}
        original = app_module.request_selection
        app_module.request_selection = fake_selection
        try:
            r = self.tc.post("/api/command", json={"command": "select_target", "arg": "3"})
            self.assertEqual(r.status_code, 200, r.text)
            self.assertEqual(r.json()["via"], "/api/selection")
            self.assertEqual(sent[-1]["track_uuid"], "5:6")
            self.assertEqual(sent[-1]["session_uuid"], "11:22")
            self.assertError(self.tc.post("/api/command", json={"command": "select_target", "arg": "4"}),
                             409, "refused")
        finally:
            app_module.request_selection = original


if __name__ == "__main__":
    unittest.main()
