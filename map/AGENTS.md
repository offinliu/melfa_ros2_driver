# melfa_ros2_driver system map

A walkable map of the repository: one card per noun (a file, type or config that matters), so a change can be planned without reading the whole tree. The source stays the truth; cards cite it.

## Where things live

| Path | What it holds |
|---|---|
| [CONTEXT.md](CONTEXT.md) | how to walk the map, the three universes, names that mean two things |
| [objects/](objects/CONTEXT.md) | noun cards in six clusters, each with a generated `_index.md` |
| `_meta/schema.md` | the closed card types and frontmatter fields |
| `_templates/` | `object.md`, `process.md`: every card starts as a copy |
| `_tools/index.py` | rebuilds every cluster's `_index.md` from card frontmatter |

Process cards (`processes/`) and the change-impact index (`effects/`) come in later slices; they don't exist yet.

## Route by question

| If you are asking | Go to |
|---|---|
| what is X, where does it live | [objects/CONTEXT.md](objects/CONTEXT.md), then the cluster's `_index.md`, then the card |
| what does a word mean here | [CONTEXT.md](CONTEXT.md), "Names that mean two things" |
| can I build against this | the card's `universe`: only `live` |
| how fresh is a card | its `status`: `stub`, `verified` (with date and commit) or `stale` |

## The one rule

Cards point at source; they never restate it. If a card and the code disagree, the code wins and the card is fixed.
