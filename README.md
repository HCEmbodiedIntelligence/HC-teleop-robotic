# HC-teleop-robotic Live Testing Queue (`testing-feed`)

Auto-generated on PR/CI/merge-check events and every 15 minutes by `.github/workflows/testing-feed.yml`.

Consume directly at:
`https://raw.githubusercontent.com/HCEmbodiedIntelligence/HC-teleop-robotic/testing-feed/queue.json`

- `items`: open, non-draft, mergeable, gate-passing PRs on `main` needing independent verification (prioritized by `safety_critical`, `disagrees`, `needs_human_safety_signoff`).
- `ready_to_merge`: gate-passing PRs with 2+ independent `safe to merge` checks (and >=1 maintainer sign-off for Tier 3 / `safety-critical`).
- PRs disappear automatically when merged, closed, conflicted, draft, or ready to merge.
