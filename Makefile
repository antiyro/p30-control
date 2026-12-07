.PHONY: test
test: ## codec + CLI tests against the pty simulator (no real serial port is opened)
	@$(or $(PYTHON),python3) -B -m unittest discover -s . -p 'test_p30_*.py' -v
