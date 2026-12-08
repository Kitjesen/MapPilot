"""Decision-layer package.

Functional packages:

- modules: production runtime Module entrypoints.
- goals: fast/slow goal grounding.
- llm: LLM clients and prompt builders.
- tasks: agent loop, task decomposition, execution, and planner state.
- frontiers: frontier scoring and VL-Nav helpers.
- vision: person tracking and visual servo helpers.
"""

from decision.backends import BackendManager
