# Experiment Ideas

This barebones repo is for reproducing the actual lab data path first:

```text
Luna ODiSI -> /odisi/scan -> live plots -> force/motor/strain CSV
```

Once that works, the next experiments can change the physical contact condition while preserving the same data pipeline.

Good first trial labels:

- `free_motion`
- `soft_contact`
- `hard_contact`
- `side_rub`
- `near_jam`
- `narrow_constraint`

The research direction is to test whether distributed OFDR strain can describe the mechanical state of the tool, not just produce a force-vs-strain graph.
