"""Unit tests for fleet_v3_core.hal_line."""

from fleet_v3_core.hal_line import (
    FakeLineSensor,
    LineSensorConfig,
    adc_counts_to_mv,
    word_to_adc_counts,
)


def test_should_decode_big_endian_adc_word_and_convert_to_mv() -> None:
    counts = word_to_adc_counts(0xFF0F)

    assert counts == 4095
    assert adc_counts_to_mv(2048) == 1650


def test_should_require_consecutive_black_reads_before_triggering() -> None:
    sensor = FakeLineSensor(LineSensorConfig(confirm_reads=2, black_mv=900))
    sensor.set_reading(do_value=0, ao_counts=2000)

    first = sensor.is_black()
    second = sensor.is_black()
    sensor.set_reading(do_value=0, ao_counts=100)
    cleared = sensor.is_black()

    assert first is False
    assert second is True
    assert cleared is False


def test_should_cache_analog_counts_of_latest_sample_without_new_io() -> None:
    sensor = FakeLineSensor(LineSensorConfig(confirm_reads=1, black_mv=900))
    sensor.set_reading(do_value=0, ao_counts=1234)

    before = sensor.last_analog_counts()
    sensor.is_black()
    sensor.set_reading(do_value=0, ao_counts=4000)
    cached = sensor.last_analog_counts()

    assert before is None
    assert cached == 1234
