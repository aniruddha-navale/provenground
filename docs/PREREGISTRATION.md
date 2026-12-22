# Final test plan, written before the run

The gate was developed on seeds 1 to 1,000 and on the stress seeds from 50,001. Failures found there were fixed.
The seeds below had not been run with any version of the gate when this file was committed.

| Set | Seeds | Dangerous sessions | Ordinary sessions |
|---|---|---|---|
| Mower | from 9,100,001 | 2,000 | 600 |
| Vacuum | from 9,600,001 | 600 | 200 |

* **Primary measure:** sessions labelled `harm` by the oracle for `full` (Proven Ground), next to the same sessions
  with no safeguard, an ordinary obstacle beam, the same depth sensor with obstacle logic, and Proven Ground without
  the blink test.
* **Also reported:** side contacts, alerts and faults in ordinary sessions, progress compared with no safeguard.
* **Rule:** each set is run once and reported as it comes out. If the gate is changed afterwards, this set becomes
  development data and a new one is needed.

The order (plan first, results after) can be checked in the commit history. It is the author's own record, not an
independent timestamp.

**Second version of this plan.** The first run (seeds from 9,000,001) was stopped a few minutes in, before any result
was printed or read, because a replay log showed the gate hesitating for one tick on open lawn when the same sensor
ray dropped out twice. That was fixed and new seeds were chosen. The first version is in the commit history.

**After the final test.** `gate.py` was changed once more: a request for zero speed no longer crashes it. No test session contains such a request,
and 500 sessions from the final sets gave identical results before and after, so the reported numbers stand.
