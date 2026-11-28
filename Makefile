.PHONY: help build build-web build-rust run run-lan run-ros2 dev-web test test-rust test-web sdk clean

PORT ?= 9000
DDS_DOMAIN ?= 0

help: ## Show all RoboStudio developer commands
	@echo "RoboStudio — Developer Entrypoints"
	@echo ""
	@grep -E '^[a-zA-Z0-9_-]+:.*?## .*$$' $(MAKEFILE_LIST) | awk 'BEGIN {FS = ":.*?## "}; {printf "  \033[36m%-14s\033[0m %s\n", $$1, $$2}'

build-web: ## Build embedded Vue 3 + WebGL2 SPA into studio-web/dist
	cd studio-web && (test -d node_modules || npm ci) && npm run build

build-rust: ## Build single-file release binary (target/release/robostudio)
	cargo build --release --bin robostudio

build: build-web build-rust ## Full production build (frontend + Rust single binary)
	@ls -lh target/release/robostudio

run: ## Launch RoboStudio locally on http://127.0.0.1:$(PORT)
	./scripts/start.sh --port $(PORT)

run-lan: ## Launch RoboStudio bound to 0.0.0.0:$(PORT) (Jetson / Ubuntu VM / WSL2)
	./scripts/start.sh --lan --port $(PORT)

run-ros2: ## Launch in ROS 2 mode (RTPS domain $(DDS_DOMAIN) + foxglove_bridge :8765)
	./scripts/start.sh --ros2 --port $(PORT) --dds-domain $(DDS_DOMAIN)

dev-web: ## Run Vite frontend hot-reload dev server (proxies to :9000)
	cd studio-web && npm run dev

test-rust: ## Run full Rust test suite with warnings denied
	RUSTFLAGS="-D warnings" cargo test --release

test-web: ## Run TypeScript type-check & production bundle check
	cd studio-web && npm run type-check && npm run build

test: test-web test-rust ## Run full frontend + Rust verification suite

sdk: ## Install zero-dependency Python SDK (robostudio) in editable mode
	python3 -m pip install -e ./sdk/python

clean: ## Clean Rust and frontend build outputs
	cargo clean
	rm -rf studio-web/dist
