def effort_to_iq(effort, iq_limit, sign=1):
    return max(-4.0, min(4.0, sign*effort*iq_limit))

def test_mapping():
    assert effort_to_iq(1.0, 1.0) == 1.0
    assert effort_to_iq(0.25, 4.0) == 1.0
    assert effort_to_iq(-1.0, 4.0) == -4.0
