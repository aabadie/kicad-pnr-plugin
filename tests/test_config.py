"""Board configuration file <board>.pnr.toml."""
import pytest

from kicad_pnr.config import ConfigError, load_config


def test_defaults_without_file(tmp_path):
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert cfg.run.engines == ("freerouting", "pathfinder")
    assert (cfg.run.attempts, cfg.run.seed, cfg.run.time_budget_min) == (3, 1, 60.0)
    assert cfg.routing.widen is True and cfg.routing.keep_unlocked_copper is False
    assert cfg.source is None


def test_reads_board_config(tmp_path):
    (tmp_path / "b.pnr.toml").write_text('[critical.complete]\nnetclasses = ["POE"]\nisolation_mm = 2.0\n'
                                         '[routing]\nautoroute_width = { POWER = 0.25 }\n')
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert cfg.critical.complete_netclasses == ("POE",) and cfg.critical.isolation_mm == 2.0
    assert dict(cfg.routing.autoroute_width) == {"POWER": 0.25}
    assert cfg.source == str(tmp_path / "b.pnr.toml")


def test_unknown_key_is_an_error(tmp_path):
    (tmp_path / "b.pnr.toml").write_text("[routing]\ngrid = 0.1\n")
    with pytest.raises(ConfigError, match=r"routing\.grid"):
        load_config(str(tmp_path / "b.kicad_pcb"))


def test_wrong_type_is_an_error(tmp_path):
    (tmp_path / "b.pnr.toml").write_text('[run]\nattempts = "three"\n')
    with pytest.raises(ConfigError, match=r"run\.attempts"):
        load_config(str(tmp_path / "b.kicad_pcb"))


def test_placement_enabled_is_refused_until_m3(tmp_path):
    (tmp_path / "b.pnr.toml").write_text("[placement]\nenabled = true\n")
    with pytest.raises(ConfigError, match="M3"):
        load_config(str(tmp_path / "b.kicad_pcb"))


def test_freerouting_early_stop_keys(tmp_path):
    import pytest

    from kicad_pnr.config import ConfigError, load_config

    toml = tmp_path / "b.pnr.toml"
    toml.write_text("[routing]\nfreerouting_timeout_min = 25\nfreerouting_optimizer = false\n")
    cfg = load_config(str(tmp_path / "b.kicad_pcb"), str(toml))
    assert cfg.routing.freerouting_timeout_min == 25 and cfg.routing.freerouting_optimizer is False
    toml.write_text("[routing]\nfreerouting_timeout_min = 0\n")
    with pytest.raises(ConfigError):
        load_config(str(tmp_path / "b.kicad_pcb"), str(toml))
