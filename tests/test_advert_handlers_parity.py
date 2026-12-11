"""Capabilities advert MUST match the handler table exactly."""

from agibot_x2_node.node import AgibotX2Node, _ADVERTISED_VERBS


def test_advert_matches_handlers_dict():
    node = AgibotX2Node()
    assert set(node._handlers.keys()) == set(_ADVERTISED_VERBS)


def test_advert_contains_all_22_verbs():
    assert len(_ADVERTISED_VERBS) == 22


def test_namespace_is_x2():
    for verb in _ADVERTISED_VERBS:
        if not verb.startswith("robot."):
            assert verb.startswith("vendor.agibot.x2.")
