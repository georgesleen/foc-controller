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

# Open a capture file in kitest-scope: `make scope FILE=captures/usb_pd_20v_startup.kitest.json`
scope:
	@test -n "$(FILE)" || { echo "usage: make scope FILE=captures/<name>.kitest.json" >&2; exit 2; }
	cd $(KITEST_DIR) && nix develop --command ./target/debug/kitest-scope $(abspath $(FILE))

clean-captures:
	rm -rf captures
