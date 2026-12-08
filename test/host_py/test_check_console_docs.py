"""Host tests for etc/check_console_docs.py (console.md vs cli.cpp registrations and kRoCmds).

Run: .venv/bin/python3 -m pytest test/host_py/test_check_console_docs.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "etc"))
import check_console_docs as ccd  # noqa: E402

CLI = '''
    cli.addCommand("status", cmdStatus);
    cli.addBoundlessCmd("service,svc", cmdService);
    cli.addSingleArgCmd("wifi", cmdWifi);
'''
GUARD = 'inline constexpr const char *kRoCmds[] = {\n    "status", "service,svc|,list", "wifi|,ap",\n};'
MD = '''
| Command | Allowed arguments |
| --- | --- |
| `status` | None |
| `svc` | None or `list` |
| `wifi` | None or `ap` |

| Command | Description |
| --- | --- |
| `status` | Snapshot. |
| `svc` / `svc list` (alias `service`) | List. |
| `wifi`, `wifi ap [on\\|off]` | Wi-Fi. |
| `peek-struct <obj>` *(host-only)* | Host side. |
'''


def test_in_sync():
    assert ccd.problems(CLI, GUARD, MD) == []


def test_undocumented_command():
    probs = ccd.problems(CLI + 'cli.addCommand("new-cmd", f);', GUARD, MD)
    assert probs == [f'{ccd.CLI}: `new-cmd` is registered but not in a command table of {ccd.DOC}']


def test_undocumented_alias():
    probs = ccd.problems(CLI.replace('"status"', '"status,st"'), GUARD, MD)
    assert any('`st` is registered' in p for p in probs)


def test_documented_but_removed():
    probs = ccd.problems(CLI, GUARD, MD + '| `gone <x>` | Removed. |\n')
    assert probs == [f'{ccd.DOC}: `gone` is documented but not registered in {ccd.CLI}']


def test_prose_mention_does_not_document():
    md = MD.replace('| `status` | Snapshot. |', '| `uptime` | Also see `status`. |')
    probs = ccd.problems(CLI + 'cli.addCommand("uptime", f);', GUARD, md)
    assert any('`status` is registered' in p for p in probs)


def test_host_only_registered():
    probs = ccd.problems(CLI + 'cli.addCommand("peek-struct", f);', GUARD, MD)
    assert any('host-only `peek-struct`' in p for p in probs)


def test_ro_entry_not_registered():
    probs = ccd.problems(CLI, GUARD.replace('"status",', '"status", "nope",'), MD)
    assert any('kRoCmds entry `nope` is not a registered command' in p for p in probs)


def test_ro_entry_alias():
    probs = ccd.problems(CLI, GUARD.replace('"service,svc|,list"', '"svc|,list"'), MD)
    assert any('`svc|,list`' not in p and 'as registered, `service,svc`' in p for p in probs)


def test_ro_entry_alias_set_differs():
    # roCmdAllowed matches the whole registration string: either side's extra alias breaks it
    probs = ccd.problems(CLI, GUARD.replace('"service,svc|,list"', '"service|,list"'), MD)
    assert any('`service` must name the command as registered, `service,svc`' in p for p in probs)
    cli = CLI.replace('"service,svc"', '"service,svc,sv"')
    md = MD.replace('(alias `service`)', '(aliases `service`, `sv`)')
    probs = ccd.problems(cli, GUARD, md)
    assert any('`service,svc` must name the command as registered, `service,svc,sv`' in p for p in probs)


def test_commented_out_registration():
    for cli in (CLI.replace('    cli.addCommand("status"', '    // cli.addCommand("status"'),
                CLI.replace('    cli.addCommand("status", cmdStatus);', '#if 0\n    cli.addCommand("status", f);\n#endif'),
                CLI.replace('    cli.addCommand("status", cmdStatus);', '/* cli.addCommand("status", f); */')):
        probs = ccd.problems(cli, GUARD, MD)
        assert any('`status` is documented but not registered' in p for p in probs), cli


def test_if0_else_branch_counts():
    cli = CLI.replace('    cli.addCommand("status", cmdStatus);',
                      '#if 0\n    cli.addCommand("x", f);\n#else\n    cli.addCommand("status", f);\n#endif')
    assert ccd.problems(cli, GUARD, MD) == []


def test_string_with_slashes_is_not_a_comment():
    cli = 'cli.addCommand("url", f); // "x"\nconst char *u = "http://h"; cli.addCommand("status", f);' + CLI
    assert ccd.registered(cli).keys() >= {'url', 'status'}


def test_first_cell_mention_does_not_document():
    md = MD.replace('| `status` | Snapshot. |', '| `uptime` (then `status`) | Uptime. |')
    probs = ccd.problems(CLI + 'cli.addCommand("uptime", f);', GUARD, md)
    assert any('`status` is registered' in p for p in probs)


def test_ro_duplicate_under_alias():
    md = MD.replace('| `svc` | None or `list` |', '| `svc` | None or `list` |\n| `service` | None or `list` |')
    probs = ccd.problems(CLI, GUARD, md)
    assert probs == [f'{ccd.DOC}: read-only table lists `service,svc` in more than one row']


def test_ro_args_drift():
    probs = ccd.problems(CLI, GUARD, MD.replace('| `wifi` | None or `ap` |', '| `wifi` | None |'))
    assert probs == [f"{ccd.DOC}: read-only `wifi` allows [''], kRoCmds ['', 'ap']"]


def test_ro_any_and_star_values():
    guard = GUARD.replace('"wifi|,ap"', '"wifi|*", "ha|,find *"')
    cli = CLI + 'cli.addBoundlessCmd("ha", cmdHa);'
    md = MD.replace('| `wifi` | None or `ap` |', '| `wifi` | Any |\n| `ha` | None, or `find` with or without a time |')
    md += '| `ha`, `ha find [ms]` | HA. |\n'
    assert ccd.problems(cli, guard, md) == []


def test_ro_table_missing_entry_and_extra():
    probs = ccd.problems(CLI, GUARD.replace('"status", ', ''), MD)
    assert probs == [f'{ccd.DOC}: read-only table names `status`, which kRoCmds does not']
    probs = ccd.problems(CLI, GUARD, MD.replace('| `status` | None |', '| `status`, `wifi` | None |'))
    assert probs == [f'{ccd.DOC}: read-only table lists `wifi` in more than one row']
    probs = ccd.problems(CLI, GUARD, MD.replace('| `status` | None |\n', ''))
    assert probs == [f'{ccd.DOC}: read-only table misses kRoCmds entry `status`']


def test_ro_table_absent():
    md = MD.split('| Command | Description |')[1]
    probs = ccd.problems(CLI, GUARD, '| Command | Description |' + md)
    assert probs == [f'{ccd.DOC}: read-only table (| Command | Allowed arguments |) not found']


def test_no_kro_list_fails():
    try:
        ccd.problems(CLI, 'nothing here', MD)
    except SystemExit as e:
        assert 'kRoCmds not found' in str(e)
    else:
        raise AssertionError('missing kRoCmds must fail')


def test_repo_in_sync():
    assert ccd.main() == 0
