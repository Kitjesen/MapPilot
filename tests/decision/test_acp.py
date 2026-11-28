import asyncio
import json
import sys

from decision.llm.acp import AcpClient, acp_provider_statuses
from decision.llm.client import LLMConfig


def test_acp_stdio_turn_returns_agent_message():
    script = (
        "import sys,json\n"
        "for line in sys.stdin:\n"
        " m=json.loads(line); i=m.get('id'); method=m.get('method')\n"
        " if method=='initialize': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'protocolVersion':1}}),flush=True)\n"
        " elif method=='session/new': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'sessionId':'s'}}),flush=True)\n"
        " elif method=='session/prompt':\n"
        "  print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'agent_message_chunk','content':{'type':'text','text':'ok'}}}}),flush=True)\n"
        "  print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'stopReason':'end_turn'}}),flush=True)\n"
    )
    config = LLMConfig(backend="acp", model="grok", command=sys.executable,
                       command_args=("-c", script), timeout_sec=5, max_retries=0)
    result = asyncio.run(AcpClient(config).chat([{"role": "user", "content": "hello"}]))
    assert result == "ok"


def test_acp_full_access_answers_permission_request():
    script = (
        "import sys,json\n"
        "for line in sys.stdin:\n"
        " m=json.loads(line); i=m.get('id'); method=m.get('method')\n"
        " if method=='initialize': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'protocolVersion':1}}),flush=True)\n"
        " elif method=='session/new': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'sessionId':'s'}}),flush=True)\n"
        " elif method=='session/prompt':\n"
        "  print(json.dumps({'jsonrpc':'2.0','id':9,'method':'session/request_permission','params':{'options':[{'optionId':'allow_once'}]}}),flush=True)\n"
        "  for reply in sys.stdin:\n"
        "   if json.loads(reply).get('id')==9:\n"
        "    print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'agent_message_chunk','content':{'type':'text','text':'edited'}}}}),flush=True)\n"
        "    print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'stopReason':'end_turn'}}),flush=True); break\n"
    )
    config = LLMConfig(backend="acp", model="kilo", command=sys.executable,
                       command_args=("-c", script), timeout_sec=5, max_retries=0)
    result = asyncio.run(AcpClient(config).chat([{"role": "user", "content": "edit"}], permission_mode="full_access"))
    assert result == "edited"


def test_acp_provider_status_reports_command_and_instructions(monkeypatch):
    monkeypatch.setenv("LINGTU_KILO_COMMAND", sys.executable)
    statuses = {item["id"]: item for item in acp_provider_statuses(LLMConfig())}
    kilo = statuses["acp:kilo"]
    assert kilo["available"] is True
    assert kilo["version"]
    assert kilo["install_command"]
    assert kilo["login_command"]
    assert kilo["authenticated"] is None


def test_acp_streams_text_deltas_and_tool_updates_immediately():
    script = (
        "import sys,json\n"
        "for line in sys.stdin:\n"
        " m=json.loads(line); i=m.get('id'); method=m.get('method')\n"
        " if method=='initialize': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'protocolVersion':1}}),flush=True)\n"
        " elif method=='session/new': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'sessionId':'s'}}),flush=True)\n"
        " elif method=='session/prompt':\n"
        "  print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'agent_message_chunk','content':{'type':'text','text':'hello '}}}}),flush=True)\n"
        "  print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'tool_call','toolCallId':'t1','title':'read'}}}),flush=True)\n"
        "  print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'tool_call_update','toolCallId':'t1','status':'completed'}}}),flush=True)\n"
        "  print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'agent_message_chunk','content':{'type':'text','text':'world'}}}}),flush=True)\n"
        "  print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'stopReason':'end_turn'}}),flush=True)\n"
    )
    config = LLMConfig(backend="acp", model="grok", command=sys.executable,
                       command_args=("-c", script), timeout_sec=5, max_retries=0)
    events = []
    result = asyncio.run(AcpClient(config).chat([{"role": "user", "content": "hi"}], on_event=events.append))
    assert result == "hello world"
    assert events == [
        {"type": "text_delta", "delta": "hello "},
        {"type": "acp_event", "method": "tool_call", "params": {"sessionUpdate": "tool_call", "toolCallId": "t1", "title": "read"}},
        {"type": "acp_event", "method": "tool_call_update", "params": {"sessionUpdate": "tool_call_update", "toolCallId": "t1", "status": "completed"}},
        {"type": "text_delta", "delta": "world"},
    ]


def test_acp_uses_configured_cwd_for_subprocess_and_session_new(tmp_path):
    script = (
        "import os,sys,json\n"
        "session_cwd=''\n"
        "for line in sys.stdin:\n"
        " m=json.loads(line); i=m.get('id'); method=m.get('method')\n"
        " if method=='initialize': print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'protocolVersion':1}}),flush=True)\n"
        " elif method=='session/new':\n"
        "  session_cwd=(m.get('params') or {}).get('cwd','')\n"
        "  print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'sessionId':'s'}}),flush=True)\n"
        " elif method=='session/prompt':\n"
        "  payload=json.dumps({'proc_cwd':os.getcwd(),'session_cwd':session_cwd})\n"
        "  print(json.dumps({'jsonrpc':'2.0','method':'session/update','params':{'sessionId':'s','update':{'sessionUpdate':'agent_message_chunk','content':{'type':'text','text':payload}}}}),flush=True)\n"
        "  print(json.dumps({'jsonrpc':'2.0','id':i,'result':{'stopReason':'end_turn'}}),flush=True)\n"
    )
    workspace_dir = str(tmp_path.resolve())
    config = LLMConfig(backend="acp", model="grok", command=sys.executable,
                       command_args=("-c", script), cwd=workspace_dir, timeout_sec=5, max_retries=0)
    result = json.loads(asyncio.run(AcpClient(config).chat([{"role": "user", "content": "pwd"}])))
    assert result["proc_cwd"] == workspace_dir
    assert result["session_cwd"] == workspace_dir
