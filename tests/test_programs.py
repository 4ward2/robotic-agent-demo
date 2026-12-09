"""Block program storage: examples, user saves, names and validation."""

from __future__ import annotations

import json

import pytest

from robot_agent.console import programs

SQUARE = {
    "version": 1,
    "blocks": [{"move": "forward", "mm": 20}, {"turn": "left", "deg": 5}],
}
WORKSPACE = {"blocks": {"languageVersion": 0, "blocks": [{"type": "robot_move_forward"}]}}


@pytest.fixture()
def data_dir(tmp_path, monkeypatch):
    monkeypatch.setenv("RA_DATA_DIR", str(tmp_path))
    return tmp_path


def test_examples_are_listed_read_only(data_dir):
    items = programs.list_programs()
    names = {item["name"] for item in items}
    assert {"square", "blind-distance", "turn-and-return"} <= names
    by_name = {item["name"]: item for item in items}
    assert by_name["square"]["source"] == "example"
    assert by_name["square"]["has_scene"] is True
    assert isinstance(by_name["square"]["updated"], float)
    assert not any(name.endswith("-scene") for name in names), "scenes are not programs"

    loaded = programs.load_program("square")
    assert loaded["source"] == "example"
    assert loaded["program"]["version"] == 1
    assert loaded["program"]["blocks"]
    assert loaded["workspace"] is None


def test_unknown_and_invalid_names_are_refused(data_dir):
    with pytest.raises(KeyError):
        programs.load_program("does-not-exist")
    for bad in ("", "../escape", "a/b", "x" * 65, "name with space", "name.json"):
        with pytest.raises(ValueError):
            programs.load_program(bad)


def test_save_then_load_round_trips_program_and_workspace(data_dir):
    saved = programs.save_program("my-pick", SQUARE, WORKSPACE)
    assert saved["name"] == "my-pick" and saved["source"] == "user"
    assert saved["program"] == SQUARE
    assert saved["workspace"] == WORKSPACE

    path = data_dir / "programs" / "my-pick.json"
    assert path.is_file()
    on_disk = json.loads(path.read_text(encoding="utf-8"))
    assert on_disk["format"] == programs.FORMAT
    assert on_disk["program"] == SQUARE
    assert on_disk["updated"]

    assert not list((data_dir / "programs").glob("*.tmp")), "the write must be atomic"

    again = programs.load_program("my-pick")
    assert again["program"] == SQUARE and again["workspace"] == WORKSPACE
    listed = {item["name"]: item for item in programs.list_programs()}
    assert listed["my-pick"]["source"] == "user"
    assert listed["my-pick"]["updated"] == again["updated"]


def test_a_user_program_overrides_an_example_with_the_same_name(data_dir):
    replacement = {"version": 1, "blocks": [{"move": "up", "mm": 5}]}
    programs.save_program("square", replacement)

    loaded = programs.load_program("square")
    assert loaded["source"] == "user"
    assert loaded["program"] == replacement

    matches = [item for item in programs.list_programs() if item["name"] == "square"]
    assert len(matches) == 1 and matches[0]["source"] == "user"


def test_invalid_programs_are_rejected_before_writing(data_dir):
    bad_programs = [
        {"version": 1, "blocks": [{"move": "sideways", "mm": 5}]},
        {"version": 2, "blocks": []},
        {"blocks": []},
        "not-a-program",
    ]
    for bad in bad_programs:
        with pytest.raises(ValueError):
            programs.save_program("broken", bad)
    assert not (data_dir / "programs" / "broken.json").exists()

    with pytest.raises(ValueError):
        programs.save_program("broken", SQUARE, workspace="nope")

    for bad_name in ("../escape", "x" * 65, "with space", ""):
        with pytest.raises(ValueError):
            programs.save_program(bad_name, SQUARE)
    assert not (data_dir / "programs").exists()


def test_unicode_and_dash_names_are_accepted(data_dir):
    saved = programs.save_program("取料-1", SQUARE)
    assert saved["name"] == "取料-1"
    assert programs.load_program("取料-1")["program"] == SQUARE


def test_scene_lookup(data_dir):
    scene = programs.scene_for("blind-distance")
    assert isinstance(scene, dict) and scene
    assert programs.scene_for("turn-and-return") is None
    assert programs.scene_for("blind-distance-scene") is None
