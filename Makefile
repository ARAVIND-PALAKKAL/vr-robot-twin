# RobotTwin -- build, test and package targets.
#
# Everything here runs without Unity. The Unity layer is compiled by the
# editor itself; see docs/unity-setup.md.

DOTNET     ?= dotnet
CONFIG     ?= Release
CORE       := src/RobotTwin.Core/RobotTwin.Core.csproj
TESTS      := tests/RobotTwin.Core.Tests/RobotTwin.Core.Tests.csproj
URDFCHECK  := tools/UrdfCheck/UrdfCheck.csproj
PLUGIN_DIR := unity/Assets/Plugins

.PHONY: all build test check samples unity-plugin clean

all: build test check unity-typecheck

build:
	$(DOTNET) build $(CORE) -c $(CONFIG) --nologo

# 50 tests, no external test framework: see tests/README-harness.md for why.
test:
	$(DOTNET) run --project $(TESTS) -c $(CONFIG) --nologo

# Parses every sample URDF and dumps forward kinematics. Non-zero exit if any
# file stops parsing, which makes this usable as a CI smoke test.
check: samples

samples:
	$(DOTNET) build $(URDFCHECK) -c $(CONFIG) --nologo
	@for f in samples/*.urdf; do \
	  echo "== $$f"; \
	  ./tools/UrdfCheck/bin/$(CONFIG)/net8.0/urdfcheck "$$f" > /dev/null || exit 1; \
	  echo "   ok"; \
	done

# Publishes Core as a managed assembly for Unity to reference. Unity cannot
# consume a .csproj, and compiling the sources inside Unity would build them
# against a different runtime profile than the tests do.
unity-plugin:
	$(DOTNET) publish $(CORE) -c $(CONFIG) --nologo -o build/core
	mkdir -p $(PLUGIN_DIR)
	cp build/core/RobotTwin.Core.dll $(PLUGIN_DIR)/
	@echo "Copied RobotTwin.Core.dll to $(PLUGIN_DIR)/"

clean:
	rm -rf build
	find . -type d \( -name obj -o -name bin \) -prune -exec rm -rf {} +

# Type-checks the Unity layer against a stub of the Unity API. Catches C#
# errors and misuse of Core; cannot prove the scripts compile in Unity.
# See tools/UnityShim/README.md.
.PHONY: unity-typecheck
unity-typecheck:
	$(DOTNET) build tools/UnityShim/UnityShim.csproj -c $(CONFIG) --nologo
