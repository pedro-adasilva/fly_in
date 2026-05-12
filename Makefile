VENV := .venv
PYTHON := $(VENV)/bin/python
PIP := $(VENV)/bin/pip
FLAKE8 := $(VENV)/bin/flake8
MYPY := $(VENV)/bin/mypy

$(VENV)/bin/python:
	python3 -m venv $(VENV)
	$(PIP) install -r requirements.txt

install: $(VENV)/bin/python

run: $(VENV)/bin/python
	$(PYTHON) fly_in.py

debug: install
	$(PYTHON) -m pdb fly_in.py

clean: install
	rm -rf $(VENV) __pycache__ .mypy_cache movements.txt

lint: install
	$(FLAKE8) fly_in.py init.py objects.py parsing.py planner.py simulator.py
	$(MYPY) . --warn-return-any --warn-unused-ignores --ignore-missing-imports --disallow-untyped-defs --check-untyped-defs

lint-strict: install
	$(FLAKE8) fly_in.py init.py objects.py parsing.py planner.py simulator.py
	$(MYPY) . --strict

.PHONY: install run debug clean lint lint-strict