import pytest

from dual_nero_adaptive_grasp.fingertip_calibration_core import (
    axis_stats,
    normal_vector_from_press,
    select_normal_axis,
    select_tangent_axes,
)


def test_axis_stats() -> None:
    stats = axis_stats([
        [1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        [3.0, 4.0, 5.0, 6.0, 7.0, 8.0],
    ])
    assert stats.mean == pytest.approx((2, 3, 4, 5, 6, 7))
    assert stats.std == pytest.approx((1, 1, 1, 1, 1, 1))
    assert stats.span == pytest.approx((2, 2, 2, 2, 2, 2))


def test_normal_axis_and_negative_sign() -> None:
    result = select_normal_axis(
        [0, 0, 0, 0, 0, 0],
        [0.1, -0.2, -3.5, 0.1, 0.0, 0.0],
    )
    assert result.axis == 2
    assert result.sign == -1.0
    assert result.confidence > 1.0


def test_tangent_axes_exclude_normal() -> None:
    result = select_tangent_axes(
        normal_reference_mean=[0, 0, 3.0, 0, 0, 0],
        tangent_direction_1_mean=[1.5, 0.1, 3.1, 0.2, 0, 0],
        tangent_direction_2_mean=[0.1, -2.0, 2.9, 0, 0.1, 0],
        normal_axis=2,
    )
    assert set(result.axes) == {0, 1}
    assert result.confidence > 1.0


def test_tiny_normal_response_is_rejected() -> None:
    with pytest.raises(ValueError):
        select_normal_axis([0] * 6, [0.001] * 6, minimum_response=0.01)


def test_normal_vector_from_press() -> None:
    vector = normal_vector_from_press(
        [1.0, 2.0, 3.0, 0.0, 0.0, 0.0],
        [1.0, 2.0, 5.0, 0.0, 0.0, 0.0],
    )
    assert vector == pytest.approx((0.0, 0.0, 1.0))

    vector = normal_vector_from_press(
        [0.0] * 6,
        [1.0, 1.0, 0.0, 0.0, 0.0, 0.0],
    )
    assert vector[0] == pytest.approx(2 ** -0.5)
    assert vector[1] == pytest.approx(2 ** -0.5)
    assert vector[2] == pytest.approx(0.0)
