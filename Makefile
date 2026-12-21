KITEST_DIR ?= $(abspath ../kitest)
REPO_DIR := $(abspath .)

.PHONY: test captures scope clean-captures

# Run all PCB schematic simulation tests (fast, no capture files written on pass).
test:
	cd $(KITEST_DIR) && nix develop --command bash -c \
		'PATH="/run/current-system/sw/bin:$$PATH" PYTHONPATH=crates/kitest-py/python pytest -v -p kitest.pytest_plugin --captures-dir=$(REPO_DIR)/captures $(REPO_DIR)/pcb/tests'

# Run tests and save all transient/AC captures to captures/ for viewing in kitest-scope.
captures:
	cd $(KITEST_DIR) && nix develop --command bash -c \
		'PATH="/run/current-system/sw/bin:$$PATH" PYTHONPATH=crates/kitest-py/python pytest -v -p kitest.pytest_plugin --captures --captures-dir=$(REPO_DIR)/captures $(REPO_DIR)/pcb/tests'

# Open captures in kitest-scope (pass FILE=... for one, or omit to open all in tabs).
scope:
	@if [ -n "$(FILE)" ]; then \
		cd $(KITEST_DIR) && nix develop --command ./target/debug/kitest-scope $(abspath $(FILE)); \
	else \
		cd $(KITEST_DIR) && nix develop --command ./target/debug/kitest-scope $(REPO_DIR)/captures/*.kitest.json; \
	fi

clean-captures:
	rm -rf captures
