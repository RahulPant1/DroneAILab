"""🧭 The learning path covers every lesson and experiment once, and docs/learn/README.md matches it."""

from fastapi.testclient import TestClient

from backend import learn_path
from backend.api import app


def test_every_lesson_and_experiment_appears_exactly_once():
    assert learn_path.check() == []


def test_readme_is_up_to_date():
    assert learn_path.README.read_text(encoding="utf-8") == learn_path.readme(), \
        "run: .venv/bin/python -m backend.learn_path --write"


def test_api_serves_the_path_with_titles():
    d = TestClient(app).get("/api/learn-path").json()
    assert [s["id"] for s in d["stages"]] == ["flying", "control", "knowing", "autonomy", "ardupilot", "beyond"]
    first = d["stages"][0]["steps"][0]
    assert first["lesson"] == "01-thrust-and-hover" and first["title"] == "Thrust and hover"
    labs = [lab for s in d["stages"] for step in s["steps"] for lab in step["labs"]]
    assert len(labs) == 30 and all(lab["title"] and lab["number"] for lab in labs)
