from __future__ import annotations

from decision.semantic_navigation.query import parse_object_query, parse_relation_filter


def test_water_request_becomes_one_canonical_geometry_query() -> None:
    query = parse_object_query("帮我找一瓶水")

    assert query is not None
    assert query.label == "water_bottle"
    assert query.quantity == 1
    assert "水瓶" in query.aliases
    assert "water bottle" in query.aliases


def test_water_aliases_share_the_same_target_label() -> None:
    labels = {parse_object_query(text).label for text in ("找水瓶", "find a bottle of water", "找到矿泉水")}

    assert labels == {"water_bottle"}


def test_place_command_is_not_an_object_query() -> None:
    assert parse_object_query("去会议室") is None


def test_polite_request() -> None:
    for text in ("帮我找一下桌上的红杯子。", "麻烦你再帮我找找桌上的红杯子吧", "请帮我找一找桌上的红杯子"):
        query = parse_object_query(text)
        assert query and query.phrase == "桌上的红杯子"
    assert parse_object_query("能不能帮我暂停一下") is None
    assert parse_object_query("请带我去会议室") is None
    assert parse_object_query("帮我看看") is None
    assert parse_object_query("请帮我找一下 red travel mug").phrase == "red travel mug"


def test_relational_object_queries() -> None:
    zh_near = parse_object_query("帮我找显示器旁边的红杯子")
    assert zh_near is not None
    assert zh_near.relation == "next_to"
    assert zh_near.anchor == "显示器"
    assert zh_near.label == "红杯子"

    zh_on = parse_object_query("找桌子上的那只杯子")
    assert zh_on is not None
    assert zh_on.relation == "on"
    assert zh_on.anchor == "桌子"
    assert zh_on.label == "杯子"

    zh_under = parse_object_query("帮我找架子下面的箱子")
    assert zh_under is not None
    assert zh_under.relation == "under"
    assert zh_under.anchor == "架子"
    assert zh_under.label == "箱子"

    en_on = parse_object_query("find the red cup on the desk")
    assert en_on is not None
    assert en_on.relation == "on"
    assert en_on.anchor == "desk"
    assert en_on.label == "redcup"

    en_near = parse_object_query("find a mug next to the monitor")
    assert en_near is not None
    assert en_near.relation == "next_to"
    assert en_near.anchor == "monitor"
    assert en_near.label == "mug"

    en_left = parse_object_query("locate cup to the left of the laptop")
    assert en_left is not None
    assert en_left.relation == "left_of"
    assert en_left.anchor == "laptop"
    assert en_left.label == "cup"

    # Must not mis-split "bottle of water" as a spatial relation.
    water = parse_object_query("find a bottle of water")
    assert water is not None and water.relation == "" and water.anchor == ""
    assert parse_relation_filter("bottle of water") == ("bottle of water", "", "")
