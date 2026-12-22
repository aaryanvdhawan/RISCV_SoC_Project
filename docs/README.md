# Documentation (`docs/`)

Return to the [main README](../readme.md).

| Path | Contents |
| --- | --- |
| [`RTL_Documentation.pdf`](RTL_Documentation.pdf) | Compiled, bookmarked single-PDF hardware reference, grouped by RTL subsystem (auto-generated) |
| [`rtl_docs_db/`](rtl_docs_db) | Structured per-module JSON specs: `rtl_docs_db/<Stage>/<Module>.json` (ports, parameters, structs/enums, FSM skeletons, hierarchy, content hashes) |
| [`ROADMAP.md`](ROADMAP.md) | Phase-by-phase development roadmap |
| [`RISCV_CARD.pdf`](RISCV_CARD.pdf) | RISC-V reference card |

## RTL Documentation Database

- The JSON database is the **single source of truth** for black-box DV: testbenches are derived only from it (see [`verif/`](../verif/README.md)).
- Stages mirror [`rtl/`](../rtl/README.md): `Top_Level`, `Fetch`, `Decode`, `Rename`, `Issue`, `Execute`, `Memory`, `Commit`, `Other`. It also includes formal `*_core` wrappers (`AXI_Interconnect_core`, `PLIC_AXI_core`, `GPIO_AXI_core`) and `axi4_if`.
- Do not hand-edit generated files; use the `sv-doc-gen` skill CLI:

```bash
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py status
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --modified
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check <Module> --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render   # rebuild the PDF
```

See [`.agents/README.md`](../.agents/README.md) for the skill details.

