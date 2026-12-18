# sim_integrator

Pure Layer 4 integrator repo (zero C++ code) that composes plugins installed into the shared ccc prefix (`~/.local/ccc/lib/ccc/plugins`) and automatically loads their contract lockfiles from `~/.local/ccc/share/ccc/contracts/*/contracts.lock`.

## Run
```bash
# Deterministic replay (50 steps = 0.5s sim time)
./run.sh --replay --ticks 50 --metrics

# Live multi-threaded run
./run.sh --duration-ms 500 --metrics
```

## Local Plugin Overrides
Drop a freshly built `.so` into `./local_plugins/` to override any single plugin from `~/.local/ccc/lib/ccc/plugins` without touching the rest of the system.
