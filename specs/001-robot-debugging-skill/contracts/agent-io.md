# Contract: agent inputs and outputs

All agents are started with the Agent tool. Agents that can run in parallel go in one message.

| Role | model | Gets | Returns | Never |
|---|---|---|---|---|
| Gate runner | haiku | the gate commands (R1–R3) | a GateResult block | interprets the symptom |
| Read-site searcher | haiku | one input name, the scope files | ReadSite list (`file:line` + excerpt of at most 15 lines) | judges behavior |
| Log filter | haiku | log path, tag list, time window | matching lines, at most 200 | guesses causes |
| Implementer | sonnet | one Opus plan: a test spec (input sequence, expected) and the fix spec | diff summary, test output before and after the fix | adds scope beyond the plan |
| Tracer (full only) | opus | one input family, its ReadSites, the fault checklist | CandidateFinding list | sees other tracers' output |
| Verifier (full only) | opus | the claim (`fault_id`, `file:line`) and the code paths only | the input sequence plus expected and actual, or `cannot reproduce` | sees the finder's reasoning |

**Lite limits:** one main Opus, at most one Sonnet, any number of Haiku.

**Full limits:** add 2–4 Opus agents, keeping the total around 10 or fewer.
