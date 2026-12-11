"""Host tests for etc/check_docs_drift.py: each check fails on a constructed drift, and input it cannot parse
fails the run instead of passing.

Run: .venv/bin/python3 -m pytest test/host_py/test_check_docs_drift.py
"""
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "etc"))
import check_docs_drift as cdd  # noqa: E402


def test_repo_docs_in_sync():
    assert cdd.main(["--root", str(ROOT)]) == 0


# paths

def test_missing_path_flagged_existing_passes():
    pages = {"a.md": "See `src/control/mppt.cpp:12` and `src/mppt.cpp`.\n"}
    bad = cdd.path_findings(pages, lambda p: p == "src/control/mppt.cpp")
    assert bad == ["a.md:1: path src/mppt.cpp does not exist"]


def test_paths_skipped_in_fences_globs_history_and_relative_links():
    pages = {"a.md": "```\nsrc/gone.cpp\n```\n`src/x/*.cpp` `config/<name>/conf`\n"
                     "`src/web/server.cpp` (since removed)\n[c](config/ble.md) `config/myboard`\n"}
    assert cdd.path_findings(pages, lambda p: False) == []


def test_path_forms_dot_prefix_flag_value_and_placeholder_in_other_token():
    pages = {"a.md": "`./etc/gone.py --ip <host>` `--from=etc/gone2.py` `sdkconfig.d/gone` `partitions.csv`\n"}
    bad = cdd.path_findings(pages, lambda p: False)
    assert bad == ["a.md:1: path etc/gone.py does not exist", "a.md:1: path etc/gone2.py does not exist",
                   "a.md:1: path sdkconfig.d/gone does not exist", "a.md:1: path partitions.csv does not exist"]


def test_history_exemption_needs_a_history_phrase():
    pages = {"a.md": "Flash the image built earlier with `etc/gone.py`.\n\n"
                     "Run `etc/migrate_side_keys.py` then `etc/gone2.py`.\n\n"
                     "Older firmware read `etc/old.py`.\nIt also read `etc/old2.py`.\n"}
    bad = cdd.path_findings(pages, lambda p: p == "etc/migrate_side_keys.py")
    assert bad == ["a.md:1: path etc/gone.py does not exist", "a.md:3: path etc/gone2.py does not exist"]


def _git_repo(tmp_path, files, ignore=""):
    for rel, txt in files.items():
        (tmp_path / rel).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / rel).write_text(txt)
    (tmp_path / ".gitignore").write_text(ignore)
    subprocess.run(["git", "init", "-q", str(tmp_path)], check=True)
    subprocess.run(["git", "-C", str(tmp_path), "add", "-A"], check=True)
    return tmp_path


def test_exists_is_tracked_files_not_gitignore_patterns(tmp_path):
    root = _git_repo(tmp_path, {"etc/test_coredump.py": "", "src/a/b.h": ""}, ignore="coredump*\n")
    exists = cdd.make_exists(root)
    assert exists("etc/test_coredump.py") and exists("src/a") and exists("src/a/") and exists("etc/mqtt.env")
    assert not exists("etc/coredump_gone.py")  # matches a .gitignore pattern, but is not a file
    assert not exists("src/gone.h")


def test_github_link_into_repo_checked():
    pages = {"a.md": "[x](https://github.com/fl4p/fugu-mppt-firmware/blob/main/etc/gone.py)\n"}
    assert cdd.path_findings(pages, lambda p: False) == ["a.md:1: path etc/gone.py does not exist"]


# kconfig

KCONFIG = """
menu "Fugu"
    config FUGU_WITH_A
        bool "a"
        default y
    config FUGU_WITH_B
        bool "b"
        default n
    config FUGU_WITH_C
        bool "c"
        default y if IDF_TARGET_ESP32S3
    config FUGU_SLOTS
        int "slots"
        default 4
    choice FUGU_GATE_DRIVER
        config FUGU_GATE_LEDC
            bool "ledc"
    endchoice
endmenu
"""
TABLE = """| Option | Default | What |
|---|---|---|
| `CONFIG_FUGU_WITH_A` | on | a |
| `CONFIG_FUGU_WITH_B` | on\\* | b |
| `CONFIG_FUGU_WITH_C` | on (S3) | c |
"""


def test_kconfig_effective_default_from_sdkconfig_defaults():
    opts = cdd.kconfig_options(KCONFIG, "CONFIG_FUGU_WITH_B=y\n")
    assert opts == {"FUGU_WITH_A": "on", "FUGU_WITH_B": "on", "FUGU_WITH_C": "cond"}
    assert cdd.kconfig_findings(opts, TABLE) == []


def test_kconfig_wrong_default_missing_and_unknown_rows():
    opts = cdd.kconfig_options(KCONFIG, "") | {"FUGU_WITH_D": "off"}
    bad = cdd.kconfig_findings(opts, TABLE + "| `CONFIG_FUGU_WITH_GONE` | off | x |\n")
    assert any("FUGU_WITH_B default is off" in b for b in bad)
    assert any("FUGU_WITH_D (Kconfig) has no table row" in b for b in bad)
    assert any("FUGU_WITH_GONE is not a bool option" in b for b in bad)


def test_kconfig_def_bool_help_text_symbol_default_and_not_set():
    k = """
    config FUGU_WITH_X
        def_bool y
    config FUGU_WITH_Y
        bool "y"
        default FUGU_WITH_NETW
    config FUGU_WITH_Z
        bool "z"
        default y
        help
          int values here are not a type,
          default n is not a default.
    config FUGU_WITH_W
        bool "w"
        default y
    """
    opts = cdd.kconfig_options(k, "# CONFIG_FUGU_WITH_W is not set\n")
    assert opts == {"FUGU_WITH_X": "on", "FUGU_WITH_Y": "cond", "FUGU_WITH_Z": "on", "FUGU_WITH_W": "off"}


def test_kconfig_rows_only_from_a_table_with_a_default_column():
    md = TABLE + "\nlater:\n\n| Option | Fragment |\n|---|---|\n| `CONFIG_FUGU_WITH_A` | sdkconfig.d/a |\n"
    assert cdd.kconfig_findings(cdd.kconfig_options(KCONFIG, "CONFIG_FUGU_WITH_B=y\n"), md) == []


def test_kconfig_unparseable_raises():
    with pytest.raises(cdd.ParseError):
        cdd.kconfig_options("menu x\nendmenu\n", "")
    with pytest.raises(cdd.ParseError):
        cdd.kconfig_findings({"FUGU_WITH_A": "on"}, "no table here\n")


# services

SERVICES_MD = """| Name | Conf | Network |
|---|---|---|
| `mqtt` | `mqtt.conf` | yes |
| `ftp` | `ftp.conf` | yes |

after
"""


def test_services_missing_and_stale_rows():
    names = cdd.service_names(['Service("mqtt", "/littlefs/conf/mqtt.conf")', 'Service("portal", "x")',
                               'Service("_scope", "x")'])
    assert names == {"mqtt", "portal"}
    bad = cdd.service_findings(names, SERVICES_MD)
    assert bad == ["reference/services.md: service 'portal' (src/) has no row in the services table",
                   "reference/services.md: service 'ftp' in the table is not registered in src/"]


def test_services_unparseable_raises():
    with pytest.raises(cdd.ParseError):
        cdd.service_names(["no services"])
    with pytest.raises(cdd.ParseError):
        cdd.service_findings({"mqtt"}, "| Other | Table |\n|---|---|\n")
    with pytest.raises(cdd.ParseError):
        cdd.service_findings({"mqtt"}, "| Name | Conf |\n|---|---|\n| mqtt | x |\n")


# renamed keys and modes

SRC = '''
    } else if (mode == "pv") {
        g_app.setupFail("converter.conf: mode=pv was renamed to mode=pvemu");
    for (auto [o, n]: {std::pair{"pv_isc", "pvemu_isc"}, {"pv_k", "pvemu_k"}}) {
        if (!converterConf.has(n)) g_app.setupFail("converter.conf: %s was renamed to %s", o, n);
    }
        for (auto k: {"en", "sd"}) {
            const std::string o = std::string("panel_") + k, n = std::string("bflow_") + k;
            if (!pin.has(n)) throw std::runtime_error("board.conf: " + o + " was renamed to " + n);
'''


def test_renames_parsed_from_all_three_forms():
    assert set(cdd.renames([SRC])) == {
        ("converter.conf", "mode=pv", "mode=pvemu"), ("converter.conf", "pv_isc", "pvemu_isc"),
        ("converter.conf", "pv_k", "pvemu_k"), ("board.conf", "panel_en", "bflow_en"),
        ("board.conf", "panel_sd", "bflow_sd")}


def test_renamed_key_and_mode_flagged_history_and_other_conf_pass():
    rens = cdd.renames([SRC])
    pages = {
        "guide/x.md": "Set `mode=pv` and `pv_isc=8`.\n\nOlder firmware named it `mode=pv`.\n\n`mode=pvemu`\n",
        "reference/config/converter.md": "| key |\n|---|\n| `pvemu_isc` |\n| `pv_k` |\n",
        "reference/config/vconv.md": "| key |\n|---|\n| `pv_isc` |\nthe plant's `vconv.conf::pv_isc`\n",
        "reference/config/board.md": "| Old key | New key |\n|---|---|\n| `panel_en` | `bflow_en` |\n\n`panel_sd` here\n",
    }
    bad = cdd.renamed_findings(rens, pages)
    assert "guide/x.md:1: `mode=pv` was renamed to mode=pvemu (converter.conf)" in bad
    # pv_isc is still a vconv.conf key, so outside converter.conf's own page it is ambiguous and not flagged
    assert not any("pv_isc=8" in b for b in bad)
    assert "reference/config/converter.md:4: `pv_k` was renamed to pvemu_k (converter.conf)" in bad
    assert "reference/config/board.md:5: `panel_sd` was renamed to bflow_sd (board.conf)" in bad
    assert not any(":3:" in b and b.startswith("guide/x.md") for b in bad)  # history paragraph
    assert not any("vconv.md" in b for b in bad)  # pv_isc is current in vconv.conf
    assert not any("board.md:3" in b for b in bad)  # migration table


def test_renamed_key_in_command_forms_flagged():
    rens = [(None, "ina22x_*", "ina226_*"), ("converter.conf", "pv_k", "pvemu_k")]
    pages = {"a.md": "`set-config sensor.conf ina22x_ov 30`\n\n`converter.conf pv_k=2`\n\n`vconv.conf pv_k=2`\n"}
    bad = cdd.renamed_findings(rens, pages)
    assert bad == ["a.md:1: `set-config sensor.conf ina22x_ov 30` was renamed to ina226_*",
                   "a.md:3: `converter.conf pv_k=2` was renamed to pvemu_k (converter.conf)"]


def test_renames_partial_parse_raises():
    with pytest.raises(cdd.ParseError):
        cdd.renames(['throw std::runtime_error(std::string(fn) + ": " + o + " was renamed to " + n);',
                     '"a.conf: x_y was renamed to z_y"'])


def test_renames_unparseable_raises():
    with pytest.raises(cdd.ParseError):
        cdd.renames(["nothing renamed here"])
    with pytest.raises(cdd.ParseError):
        cdd.renames(['for (auto k: x) { f("board.conf: " + o + " was renamed to " + n); }'])


def test_main_unevaluable_root_exits_2(tmp_path):
    assert cdd.main(["--root", str(tmp_path)]) == 2
    root = _git_repo(tmp_path / "r", {"src/a.cpp": 'Service("mqtt", "x")\n'})
    assert cdd.main(["--root", str(root)]) == 2  # sources but no docs pages


# moved

def _real():
    src = [p.read_text(errors="replace") for p in sorted((ROOT / "src").rglob("*")) if p.suffix in (".h", ".cpp", ".c")]
    pages = {str(p.relative_to(ROOT / cdd.DOCS)): p.read_text() for p in sorted((ROOT / cdd.DOCS).rglob("*.md*"))}
    return cdd.moved(src), pages


def test_moved_parsed_from_all_forms():
    mv, _ = _real()
    keys = {(c, k) for c, k, _ in mv}
    for want in [("sensor.conf", "vin_ch"), ("sensor.conf", "iout_factor"), ("sensor.conf", "vout_midpoint"),
                 ("limits.conf", "vout_max"), ("limits.conf", "iin_max"), ("converter.conf", "sync_role"),
                 ("converter.conf", "sync_phase_ns"), ("bsync.conf", "*"), ("board.conf", "ntc_ch"),
                 ("board.conf", "ina226_ov")]:
        assert want in keys, want
    assert ("sensor.conf", "ntc_ch") not in keys and ("charger.conf", "vout_max") not in keys
    assert ("converter.conf", "sync_phase_deg") in keys
    assert len(mv) == 4 * 9 + 4 + 3 + 1 + 1 + 3  # role x suffix, limits, sync, bsync, ntc_ch, ina226_*


SYNC = """
static const char *const movedSync[][2] = {
    {"a_role", "w_role"}, {"a_x","w_x"},
    {"a_1", "w_1"}, {"a_2", "w_2"}, {"a_3", "w_3"}, {"a_4", "w_4"}, {"a_5", "w_5"}, {"a_6", "w_6"},
    {"a_7", "w_7"}, {"a_8", "w_8"}, {"a_9", "w_9"}, {"a_10", "w_10"}, {"a_11", "w_11"}, {"a_12", "w_12"}};
throw std::runtime_error(std::string(fn) + ": " + o + " was moved to sync.conf " + n);
for (auto &m: movedSync) moved(converterConf, "converter.conf", m[0], m[1]);
for (auto &k: bsyncConf.keys()) moved(bsyncConf, "bsync.conf", k, k.c_str());
"""


def test_moved_sync_table_parsed_whole():
    mv = cdd.moved([SYNC])
    assert len(mv) == 15 and ("converter.conf", "a_x", "sync.conf w_x") in mv and ("bsync.conf", "*", "sync.conf") in mv


def test_moved_unparsed_callers_arrays_and_sites_raise():
    for bad in [SYNC + 'moved(boardConf, "board.conf", "sync_pin", "wired_pin");\n',
                SYNC.replace('{"a_x","w_x"},', 'kX,'),
                'LimitRoleKeys[] = {kVinMax};\nthrow std::runtime_error(std::string("limits.conf: ") + r + " is no longer read; x");',
                SYNC + 'if (x) throw std::runtime_error("tele.conf: " + k + " is no longer read"); else ESP_LOGW("a", "b");',
                SYNC + 'throw std::runtime_error("tele.conf: these keys are no longer read");']:
        with pytest.raises(cdd.ParseError):
            cdd.moved([bad])


def test_moved_keys_flagged_on_real_pages():
    mv, pages = _real()
    pages = dict(pages)
    pages["reference/config/limits.md"] += "\n| `vout_max` | 30 | stale |\n"
    pages["reference/config/sensor.md"] += "\nSet `vin_ch=2`.\n"
    pages["guide/new.md"] = ("Run `set-config limits.conf vin_max 60`.\n\n`converter.conf::sync_role`\n\n"
                             "Edit `bsync.conf`.\n\nIn `board.conf`, `ntc_ch` stays.\n")
    bad = cdd.moved_findings(mv, pages)
    assert sorted(bad) == sorted([
        f"reference/config/limits.md:{pages['reference/config/limits.md'].count(chr(10))}: `vout_max`: limits.conf vout_max moved to hv_/lv_ side key",
        f"reference/config/sensor.md:{pages['reference/config/sensor.md'].count(chr(10))}: `vin_ch=2`: sensor.conf vin_ch moved to hv_/lv_ side key",
        "guide/new.md:1: `set-config limits.conf vin_max 60`: limits.conf vin_max moved to hv_/lv_ side key",
        "guide/new.md:3: `converter.conf::sync_role`: converter.conf sync_role moved to sync.conf wired_role",
        "guide/new.md:5: `bsync.conf`: bsync.conf moved to sync.conf",
    ])  # `ntc_ch` alone, outside board.md, names no file: not covered


def test_moved_key_current_elsewhere_and_history_pass():
    mv, _ = _real()
    pages = {
        "reference/config/charger.md": "| `vout_max` | 14.4 |\n",
        "reference/config/sensor.md": "| `ntc_ch` | 3 |\n",
        "reference/config/limits.md": "Battery: `charger.conf vout_max`.\n",
        "guide/a.md": "`charger.conf::vout_max` and `sensor.conf::ntc_ch`\n\n"
                      "The beacon keys moved from\n`bsync.conf` to sync.conf.\n\n"
                      "A `board.conf::ntc_ch` left over from earlier\nfirmware fails setup.\n",
    }
    assert cdd.moved_findings(mv, pages) == []


def test_moved_scoped_history_fences_tokens_and_prose():
    mv, _ = _real()
    pages = {
        "reference/config/limits.md": ("| key | value |\n|---|---|\n| `vin_max` | 60 |\n| `hv_max` | migrated from the role keys |\n\n"
                                       "The battery cap `vout_max` lives in charger.conf.\n\n`del-config limits.conf iin_max`\n"),
        "reference/config/converter.mdx": "- `sync_role`: leader\n- `topo`: the duty moved to the HS side\n",
        "reference/config/sensor.md": "```ini\nvin_ch=2\n```\n\n`vin_rh: 47`\n",
        "guide/a.md": "`limits.conf/iin_max` `sensor.conf:vout_ch`\n\n```bash\nset-config limits.conf vin_max 60\n```\n",
    }
    bad = cdd.moved_findings(mv, pages)
    assert sorted(b.split(": `")[0] for b in bad) == sorted([
        "reference/config/limits.md:3", "reference/config/converter.mdx:1", "reference/config/sensor.md:2",
        "reference/config/sensor.md:5", "guide/a.md:1", "guide/a.md:1", "guide/a.md:4"]), bad


def test_moved_history_words_do_not_exempt_paths():
    pages = {"a.md": "The script moved to `etc/gone.py`.\n"}
    assert cdd.path_findings(pages, lambda p: False) == ["a.md:1: path etc/gone.py does not exist"]


def test_moved_partial_parse_raises():
    with pytest.raises(cdd.ParseError):
        cdd.moved(['throw std::runtime_error("tele.conf: " + k + " is no longer read, see mqtt.conf");'])
    assert cdd.moved(['ESP_LOGW("x", "board.conf %s is no longer read, remove it", k);']) == []
