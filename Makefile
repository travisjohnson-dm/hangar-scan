.PHONY: setup test score demo

setup:
	uv sync

test:
	uv run pytest -q

# make score STL=object.stl PLY=cloud.ply
score:
	uv run python -m sim.scorer "$(STL)" "$(PLY)"

# Scripted platform and collision demo, writes runs/demo/log.jsonl
demo:
	uv run python -m runner.demo "$(STL)"
