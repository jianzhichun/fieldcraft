---
name: fieldcraft-caliber
description: Build a model by a customer's caliber — the approved rules the customer's analysts work by (materials, layups, connections, loads, supports, quality gates, the questions to stop and ask). Use whenever a caliber is loaded (caliber.load) or the user names one; follow it step by step, record every rule used, and stop where it says to ask.
---

# Working by a customer's caliber

A caliber is a customer's own way of building a model, written down rule by rule, each rule with
its status, who decided it, since when and from which source. It is not advice: where it has a
rule, the rule is what the customer will check the model against. Where it has none, say so and
ask; do not fill the gap with a default of your own.

The caliber reaches the session as the approved version only (`caliber.load` reports its id,
version and sha256). Its own `SKILL.md`, when it has one, comes with it: read it first — it says
what this customer cares about and in which order. This skill is the general method.

## 1. Load and read

1. `caliber.load {"path"}`: the reply lists the rules by status and kind, the **open** rules
   with their questions, and the **stop-and-ask** rules. A refusal lists every problem with its
   JSON path; nothing of a refused caliber is used.
2. Read the open rules before anything else. Each says what to do while it is open:
   `apply_default_and_disclose` (use its `default`, and say so in the delivery),
   `stop_and_ask` (do not do that step until it is answered), `skip`.
3. `caliber.metrics`: the measures checks and triggers use. A caliber naming another is refused.

## 2. Two kinds of rule

- A **machine rule** names its `kind` (material cards, layups, beam sections, connection recipes,
  supports, gates, questions, delivery). Its data has a fixed shape; apply it as it stands.
- A **text rule** has only its `text`. Do what it says with the ordinary commands, then record
  it (`caliber.record`) with the values you used.

Every rule used — machine or text — goes into the model's audit record as `{rule, since,
values}`. The delivery's "basis" column cites these ids.

## 3. The order

Unless the customer's `SKILL.md` gives its own, work in this order and check each step before
the next:

| Step | Do | Rules | Check before going on |
|---|---|---|---|
| 0 | Are the load inputs complete? | loads (input template) | anything missing → its stop-and-ask; do not compute |
| 1 | Read the geometry; fix each part's identity | params (names), projects.<model>.geometry | the file's sha256 matches the project's |
| 2 | Each part's role and how it is modelled | roles, projects.<model>.part_plan | every part matches exactly one role; a part-by-part approval overrides a role rule |
| 3 | Geometry preparation | geometry, holes | holes filled or kept as the rules say; parts not modelled removed |
| 4 | Mid-surfaces and joins | geometry (mid-surface, join rule) | joins the rule does not cover → its stop-and-ask |
| 5 | Connection points, then the mesh | meshing | connection points are nodes before meshing |
| 6 | Materials and sections | materials, sections | every material label approved, else ask; layups, offsets and orientations as written |
| 7 | Connections | connections | every type approved, else ask; each built by its recipe |
| 8 | Loads and supports | loads, supports, projects.<model>.load_cases | resultants within the template's tolerance |
| 9 | Quality gates | quality_gates | every gate passes; a failure is repaired as the rules say, not by moving nodes by hand |
| 10 | Solve; evaluate the stop-and-ask triggers | stop_and_ask, connections (per-case) | each triggered question asked and answered before its step goes on |
| 11 | Write the delivery | deliverables | names, numbering, files per case, read-back, nothing private in what the customer sees |

## 4. Stopping to ask

A stop-and-ask rule has a trigger, a question and its answers. When a trigger fires:

1. Stop the step it blocks (`blocking: true`); a non-blocking one goes on a review list.
2. Ask with the rule's own question, its placeholders filled from the measured values. Offer
   exactly its answers.
3. Write the answer to the workspace's decisions file (`FieldZ/<model>.decisions.json`), with
   the caliber's id, version and sha256. An answer never changes the caliber itself: whether
   it becomes a rule is the customer's approval, in the next version.
4. Then do what the answer's action says: apply a rule (for every case, or only the triggered
   one), skip, wait for an updated table, or hold the delivery.

## 5. What not to do

- Do not use a superseded rule, even when it looks closer.
- Do not invent a value for an open rule that says `stop_and_ask`.
- Do not mix calibers: one session, one caliber.
- Do not show the customer names of people or of other products; the caliber's own questions
  are already worded for the customer.
