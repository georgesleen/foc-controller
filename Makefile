KITEST_DIR ?= $(abspath ../kitest)
REPO_DIR := $(abspath .)
# pytest and ngspice from kitest's shell, kicad-cli from the system.
TOOL_PATH = $$(dirname "$$(command -v pytest)"):$$(dirname "$$(command -v ngspice)"):/run/current-system/sw/bin:$$PATH
# Tests run on every physical core, up to this many. PYTEST_WORKERS=1 runs one at a time.
PYTEST_WORKERS ?= 6
# Each worker has one ngspice thread, and the tests of one file share a worker.
PYTEST = OMP_NUM_THREADS=1 PYTHONPATH=crates/kitest-py/python pytest -v -p kitest.pytest_plugin \
	-n auto --maxprocesses $(PYTEST_WORKERS) --dist loadscope --captures-dir=$(REPO_DIR)/captures

.PHONY: test captures scope clean-captures

# Run all PCB schematic simulation tests (fast, no capture files written on pass).
test:
	cd $(KITEST_DIR) && nix develop --command bash -c \
		'PATH="$(TOOL_PATH)" $(PYTEST) $(REPO_DIR)/pcb/tests'

# Run tests and save all transient/AC captures to captures/ for viewing in kitest-scope.
captures:
	cd $(KITEST_DIR) && nix develop --command bash -c \
		'PATH="$(TOOL_PATH)" $(PYTEST) --captures $(REPO_DIR)/pcb/tests'

# Open captures in kitest-scope (pass FILE=... for one, or omit to open all in tabs).
scope:
	@if [ -n "$(FILE)" ]; then \
		cd $(KITEST_DIR) && nix develop --command ./target/debug/kitest-scope $(abspath $(FILE)); \
	else \
		cd $(KITEST_DIR) && nix develop --command ./target/debug/kitest-scope $(REPO_DIR)/captures/*.kitest.json; \
	fi

clean-captures:
	rm -rf captures
