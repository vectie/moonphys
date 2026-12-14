# MoonPhys Documentation Index

This directory collects the contract, architecture, engineering handoff, and extraction provenance records for `vectie/moonphys@0.2.0`.

## Core Documents

- [README](../README.md) covers module scope, package imports, workspace layout, and validation history in English.
- [中文说明](../README_CN.md) gives the Chinese overview of module boundaries, imports, and local workspace usage.
- [Product Contract](PRODUCT_CONTRACT.md) defines owned and excluded responsibilities, the package capability matrix, and current solver limits.
- [Architecture](ARCHITECTURE.md) explains package structure, data flow, compatibility contracts, and dependency boundaries across the root, `articulation`, and `review` packages.
- [Engineering Handoff](project/HANDOFF.md) lists entry points, verification commands, workspace prerequisites, and known pitfalls for contributors.

## Package and Migration Guides

- [Articulation Guide](../articulation/README.md) documents floating-base and fixed-base tree setup, Cholesky velocity stepping, convex hull and capsule contacts, and replay inputs.
- [Extraction and Migration Record](../MIGRATION.md) tracks the 2026-10-23 extraction from `vectie/moonmoon`, compatibility facades, and verification scripts.
- [Provenance Manifest](provenance/moonmoon-moonphys-20261023/manifest.json) stores the immutable SHA-256 inventory and file mapping for the original extracted sources under `docs/provenance/`.
