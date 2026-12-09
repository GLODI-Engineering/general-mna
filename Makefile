.PHONY: binding notebooks pdfs artifacts test clean-generated

binding:
	./python/build_binding.sh

notebooks: binding
	PYTHONPATH=python python3 -W error scripts/generate_notebooks.py

pdfs: binding
	PYTHONPATH=python python3 -W error scripts/generate_pdfs.py

artifacts: notebooks pdfs

test: binding
# Scope: exactly this repository's crates, which is the single package `general-mna` --
# its lib, its examples and its integration tests. NOT `--all`: this crate takes
# continuous-blocks/pwl-devices (../general-simulator) and general-spice-core
# (../spice-lsp) as path dependencies, and `cargo fmt --all` walks path dependencies into
# those siblings' own workspaces, formatting ~100 files across three other repositories
# (#98). That made this gate red for uncommitted work next door, and `cargo fmt --all`
# without `--check` rewrote it. Those crates are checked by their own repositories' CI.
	cargo fmt -p general-mna -- --check
	cargo clippy --all-targets --features python -- -D warnings
	cargo test --all-targets
	PYTHONPATH=python python3 -W error -m unittest discover -s python/tests -v
	python3 -W error -m compileall -q python scripts
	PYTHONPATH=python python3 -W error scripts/validate_notebooks.py

clean-generated:
	rm -f python/general_mna/_native.so
	rm -f artifacts/*.aux artifacts/*.log artifacts/*.out
