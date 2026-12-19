.PHONY: setup test score

setup:
	uv sync

test:
	uv run pytest -q

# make score STL=object.stl PLY=cloud.ply
score:
	uv run python -m sim.scorer "$(STL)" "$(PLY)"
