import pytest

from uavsim.flightgear.actions import properties

TELEMETRY = {'airspeed-kt': 200.0, 'uBody-fps': 400.0, 'engine-running': True, 'engine-2-running': True}


def test_wind_comes_from_its_direction():
    found = dict(properties({'action': 'wind', 'from_deg': 90, 'speed_kt': 10, 'turbulence': 0.2}, TELEMETRY))

    assert found['/environment/config/enabled'] is False
    assert found['/environment/wind-from-north-fps'] == pytest.approx(0, abs=1e-3)
    assert found['/environment/wind-from-east-fps'] == pytest.approx(16.878, abs=1e-3)
    assert found['/environment/turbulence/magnitude-norm'] == 0.2


def test_heights_are_in_metres():
    assert properties({'action': 'altitude', 'altitude_m': 304.8}, TELEMETRY) == [
        ('/position/altitude-ft', pytest.approx(1000))
    ]


def test_failed_engine_runs_again():
    cutoff = '/controls/engines/engine[1]/cutoff'

    assert properties({'action': 'engine', 'index': 1, 'running': False}, TELEMETRY) == [(cutoff, True)]
    assert properties({'action': 'engine', 'index': 1, 'running': True}, TELEMETRY) == [
        (cutoff, False),
        ('/fdm/jsbsim/propulsion/set-running', 1),
    ]


def test_speed_needs_a_moving_aircraft():
    with pytest.raises(ValueError, match='slow'):
        properties({'action': 'speed', 'speed_kt': 200}, TELEMETRY | {'airspeed-kt': 0.0})


def test_start_resets_the_flight_model_last():
    action = {'action': 'start', 'latitude': 1, 'longitude': 2, 'altitude_m': 3, 'heading_deg': 4, 'speed_kt': 5}

    assert properties(action, TELEMETRY)[-1] == ('/fdm/jsbsim/simulation/reset', 1)


def test_other_actions_are_not_for_the_simulator():
    assert properties({'action': 'parameter', 'name': 'KP', 'value': 1}, TELEMETRY) is None
