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


def test_pathfinder_backend_and_threads_keys(tmp_path):
    toml = tmp_path / "b.pnr.toml"
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert cfg.routing.pathfinder_backend == "rust" and cfg.routing.pathfinder_threads == 1
    toml.write_text('[routing]\npathfinder_backend = "python"\npathfinder_threads = 4\n')
    cfg = load_config(str(tmp_path / "b.kicad_pcb"), str(toml))
    assert cfg.routing.pathfinder_backend == "python" and cfg.routing.pathfinder_threads == 4
    toml.write_text('[routing]\npathfinder_backend = "cuda"\n')
    with pytest.raises(ConfigError, match=r"routing\.pathfinder_backend"):
        load_config(str(tmp_path / "b.kicad_pcb"), str(toml))
    toml.write_text("[routing]\npathfinder_threads = 0\n")
    with pytest.raises(ConfigError, match=r"routing\.pathfinder_threads"):
        load_config(str(tmp_path / "b.kicad_pcb"), str(toml))


def test_net_layers_key(tmp_path):
    import pytest

    from kicad_pnr.config import ConfigError, load_config

    toml = tmp_path / "b.pnr.toml"
    toml.write_text('[routing]\nnet_layers = { "ETH_*" = "F.Cu", "SIG?" = "B.Cu" }\n')
    cfg = load_config(str(tmp_path / "b.kicad_pcb"), str(toml))
    assert dict(cfg.routing.net_layers) == {"ETH_*": "F.Cu", "SIG?": "B.Cu"}
    assert dict(load_config(str(tmp_path / "c.kicad_pcb")).routing.net_layers) == {}
    toml.write_text('[routing]\nnet_layers = { "ETH_*" = "In1.Cu" }\n')
    with pytest.raises(ConfigError, match=r"routing\.net_layers"):
        load_config(str(tmp_path / "b.kicad_pcb"), str(toml))


def test_repair_strategy_keys(tmp_path):
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert cfg.routing.repair_strategy == ("pathfinder",)
    assert (cfg.routing.repair_exact_max_connections, cfg.routing.repair_exact_time_limit_s) == (12, 60.0)
    (tmp_path / "b.pnr.toml").write_text('[routing]\nrepair_strategy = ["pathfinder", "exact"]\n'
                                         'repair_exact_max_connections = 6\nrepair_exact_time_limit_s = 20\n')
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert cfg.routing.repair_strategy == ("pathfinder", "exact")
    assert (cfg.routing.repair_exact_max_connections, cfg.routing.repair_exact_time_limit_s) == (6, 20.0)
    (tmp_path / "b.pnr.toml").write_text('[routing]\nrepair_strategy = ["pathfinder", "magic"]\n')
    with pytest.raises(ConfigError, match=r"routing\.repair_strategy"):
        load_config(str(tmp_path / "b.kicad_pcb"))


def test_escape_section(tmp_path):
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert (cfg.escape.enabled, cfg.escape.parts, cfg.escape.margin_mm) == (False, (), 1.0)
    (tmp_path / "b.pnr.toml").write_text('[escape]\nenabled = true\nparts = ["U10"]\nmargin_mm = 1.5\n'
                                         'time_limit_s = 30\n')
    cfg = load_config(str(tmp_path / "b.kicad_pcb"))
    assert (cfg.escape.enabled, cfg.escape.parts, cfg.escape.margin_mm, cfg.escape.time_limit_s) == \
        (True, ("U10",), 1.5, 30.0)
    (tmp_path / "b.pnr.toml").write_text('[escape]\npins = ["U10"]\n')
    with pytest.raises(ConfigError, match=r"escape\.pins"):
        load_config(str(tmp_path / "b.kicad_pcb"))


@pytest.mark.parametrize("text, key", [
    ('[run]\nengines = ["freerouting", "nope"]\n', r"run\.engines"),
    ('[routing]\npathfinder_backend = "c"\n', r"routing\.pathfinder_backend"),
    ('[routing]\npathfinder_reroute = "all"\n', r"routing\.pathfinder_reroute"),
    ('[routing]\npathfinder_global_tile_mm = -1\n', r"routing\.pathfinder_global_tile_mm"),
    ('[routing]\nnet_layers = { "USB*" = "In1.Cu" }\n', r"routing\.net_layers"),
    ('[routing]\nfreerouting_optimizer = 1\n', r"routing\.freerouting_optimizer"),
    ('[routing]\nfreerouting_timeout_min = 0\n', r"routing\.freerouting_timeout_min"),
    ('[nope]\nx = 1\n', r"nope"),
])
def test_every_strategy_key_is_validated(tmp_path, text, key):
    (tmp_path / "b.pnr.toml").write_text(text)
    with pytest.raises(ConfigError, match=key):
        load_config(str(tmp_path / "b.kicad_pcb"))


def test_pathfinder_memory_key(tmp_path):
    import pytest

    from kicad_pnr.config import ConfigError, load_config

    toml = tmp_path / "b.pnr.toml"
    assert load_config(str(tmp_path / "b.kicad_pcb")).routing.pathfinder_memory_mb == 4000
    toml.write_text("[routing]\npathfinder_memory_mb = 6000\n")
    assert load_config(str(tmp_path / "b.kicad_pcb"), str(toml)).routing.pathfinder_memory_mb == 6000
    toml.write_text("[routing]\npathfinder_memory_mb = 0\n")
    with pytest.raises(ConfigError, match=r"routing\.pathfinder_memory_mb"):
        load_config(str(tmp_path / "b.kicad_pcb"), str(toml))
