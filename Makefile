.PHONY: binding notebooks pdfs artifacts test clean-generated

binding:
	./python/build_binding.sh

notebooks: binding
	PYTHONPATH=python python3 -W error scripts/generate_notebooks.py

pdfs: binding
	PYTHONPATH=python python3 -W error scripts/generate_pdfs.py

artifacts: notebooks pdfs

# The gate is scripts/gates.sh, and CI runs the same file (gsim-core#170, rule 6). This target is
# kept so that `make test`, which every older note and habit names, runs that and nothing else.
test:
	./scripts/gates.sh

clean-generated:
	rm -f python/general_mna/_native.so
	rm -f artifacts/*.aux artifacts/*.log artifacts/*.out
