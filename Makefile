.PHONY: setup test score demo run serve sweep deploy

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

# Full autonomous run: make run STL=object.stl [FLEET=A] [ARGS="--draft 5"]
FLEET ?= A
run:
	uv run python -m runner.run "$(STL)" --fleet $(FLEET) $(ARGS)

# Web app on http://localhost:8000: upload an STL, play runs back, download the PLY
serve:
	uv run python -m runner.serve

# Fleets A, B and C on an aircraft, a beam and a small part
sweep:
	uv run python -m runner.sweep "$(STL)"

# Publish the hosted web app. Needs the accounts described in deploy/README.md.
deploy:
	uv run --group deploy modal deploy -m deploy.modal_app
