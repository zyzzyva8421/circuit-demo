# Circuit Schematic Demo with Qt + ELK

## Netlist Format (Simple SPICE-like)

```
* Comment line
R1 in  gnd  1k
R2 out gnd  2k
C1 in  out  10n
V1  in  gnd  5
```

Format: `<component_type><index> <node1> <node2> [value]`

Component types:
- R - Resistor
- C - Capacitor
- L - Inductor
- V - Voltage source
- I - Current source
- D - Diode
- Q - Transistor

## Project Directory

- `src/elk/`: C++ ELK layout engine
- `tests/cpp/`: C++ test and benchmark executables
- `testdata/netlists/`: local Verilog/SPICE test netlists
- `scripts/`: build, run, benchmark, and regression entry scripts
- `regression/`: baselines, snapshots, reports, and tier configuration
- `benchmarks/baseline/`: quality benchmark baselines
- `tools/elkjs/`: elkjs scripts and Node dependencies
- `docs/`: project overview and implementation plan
- `third_party/`: external/reference projects
