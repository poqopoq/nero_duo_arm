from dual_nero_pick_flow.vision_guard import ForceQuietConfig, ForceQuietDetector


def _feed(detector: ForceQuietDetector, normals, commands, dt=0.06):
    snapshot = None
    for index, (normal, command) in enumerate(zip(normals, commands)):
        detector.observe(index * dt, normal, command)
        snapshot = detector.assess()
    return snapshot


def test_force_quiet_requires_contact_stability_and_closure() -> None:
    detector = ForceQuietDetector(ForceQuietConfig(
        window_sec=1.0,
        minimum_samples=8,
        normal_span_n=0.20,
        normal_slope_n_per_s=0.15,
        minimum_normal_force_n=0.30,
        minimum_closure_counts=2,
    ))
    snapshot = _feed(
        detector,
        [1.0, 1.02, 0.99, 1.01, 1.0, 1.01, 1.0, 1.02, 1.01, 1.0],
        [100, 101, 102, 103, 104, 105, 106, 107, 108, 109],
    )
    assert snapshot.quiet
    assert snapshot.closure_counts >= 2


def test_force_quiet_rejects_rising_force() -> None:
    detector = ForceQuietDetector(ForceQuietConfig(
        window_sec=1.0,
        minimum_samples=8,
        normal_span_n=0.20,
        normal_slope_n_per_s=0.15,
    ))
    snapshot = _feed(
        detector,
        [0.5, 0.7, 0.9, 1.1, 1.3, 1.5, 1.7, 1.9, 2.1, 2.3],
        list(range(100, 110)),
    )
    assert not snapshot.quiet


def test_force_quiet_rejects_no_contact_or_no_closure() -> None:
    detector = ForceQuietDetector(ForceQuietConfig(
        window_sec=1.0,
        minimum_samples=8,
        minimum_normal_force_n=0.30,
        minimum_closure_counts=2,
    ))
    no_contact = _feed(
        detector,
        [0.05] * 10,
        list(range(100, 110)),
    )
    assert not no_contact.quiet

    detector.reset()
    no_closure = _feed(
        detector,
        [1.0] * 10,
        [100] * 10,
    )
    assert not no_closure.quiet
