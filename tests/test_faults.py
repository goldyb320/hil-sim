from hil_sim.io.faults import FaultInjector, FaultSettings
from hil_sim.io.udp import Fault


def test_no_faults_passes_everything_through():
    f = FaultInjector()
    assert f.sensor(123.0) == 123.0
    assert f.command_passes()
    assert f.limit_voltage(11.0) == 11.0


def test_freeze_holds_the_value_from_when_it_started():
    f = FaultInjector()
    f.update(FaultSettings(flags=Fault.SENSOR_FREEZE))
    assert f.sensor(500.0) == 500.0
    assert f.sensor(650.0) == 500.0  # true speed moved, reading did not
    f.update(FaultSettings())  # clear
    assert f.sensor(650.0) == 650.0
    f.update(FaultSettings(flags=Fault.SENSOR_FREEZE))  # re-arm captures a fresh value
    assert f.sensor(700.0) == 700.0
    assert f.sensor(10.0) == 700.0


def test_offset_adds_to_reading():
    f = FaultInjector()
    f.update(FaultSettings(flags=Fault.SENSOR_OFFSET, sensor_offset_rad_s=50.0))
    assert f.sensor(450.0) == 500.0


def test_noise_has_roughly_the_requested_spread():
    f = FaultInjector(seed=1)
    f.update(FaultSettings(flags=Fault.SENSOR_NOISE, sensor_noise_rad_s=10.0))
    readings = [f.sensor(500.0) for _ in range(5000)]
    mean = sum(readings) / len(readings)
    std = (sum((r - mean) ** 2 for r in readings) / len(readings)) ** 0.5
    assert abs(mean - 500.0) < 1.0
    assert 9.0 < std < 11.0


def test_loss_drops_about_the_requested_fraction():
    f = FaultInjector(seed=2)
    f.update(FaultSettings(flags=Fault.SENSOR_LOSS, sensor_loss_frac=0.3))
    dropped = sum(f.sensor(500.0) is None for _ in range(10000))
    assert 2700 < dropped < 3300


def test_settings_without_the_flag_do_nothing():
    f = FaultInjector()
    f.update(FaultSettings(sensor_offset_rad_s=50.0, sensor_loss_frac=1.0, supply_v=3.0))
    assert f.sensor(450.0) == 450.0
    assert f.limit_voltage(11.0) == 11.0


def test_link_cut_blocks_commands():
    f = FaultInjector()
    f.update(FaultSettings(flags=Fault.CMD_LINK_CUT))
    assert not f.command_passes()


def test_supply_sag_clamps_both_directions():
    f = FaultInjector()
    f.update(FaultSettings(flags=Fault.SUPPLY_SAG, supply_v=6.0))
    assert f.limit_voltage(11.0) == 6.0
    assert f.limit_voltage(-11.0) == -6.0
    assert f.limit_voltage(4.0) == 4.0


def test_bus_voltage_reads_the_sagged_supply():
    f = FaultInjector()
    assert f.bus_voltage(12.0) == 12.0
    f.update(FaultSettings(flags=Fault.SUPPLY_SAG, supply_v=4.0))
    assert f.bus_voltage(12.0) == 4.0
