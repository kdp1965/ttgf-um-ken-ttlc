all:
	rm -rf runs && ./tt/tt_tool.py --harden

shell:
	nix-shell ${OPENLANE2_ROOT}/shell.nix
