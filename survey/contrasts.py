"""Reproduce the coverage counts and task-level contrasts for the survey."""
from statistics import median
from audit import audit, compare, read, CASES, COMPARISONS


def contrasts(data):
    print("Survey calls", data["attempts"], "| accepted", data["valid"],
          "| contact", data["with_contact"], "| early stops", data["stalled"],
          "| completed without contact", data["completed_clear"])
    print("All calls accepted", data["complete"], "| all completed without contact",
          data["all_clear"])
    cases = data["case_means"]
    for family, group in data["coverage"].items():
        print("\n" + family)
        print("Methods", len(group["methods"]), "| all calls accepted", len(group["complete"]),
              "| all completed without contact", len(group["all_clear"]))
        print("Fixed group:", ", ".join(group["all_clear"]) or "none")
        print("case | planners | full-group medians | available-group medians")
        print("Each triple gives execution (s), effort and loss (%). A dash denotes no data.")
        for i in CASES:
            def summarize(planners):
                # Each planner contributes one mean of its completed, contact-free trials.
                g = [cases[p][str(i)] for p in planners if cases[p][str(i)]["completed_clear"]]
                if not g:
                    return 0, "-"
                return len(g), ", ".join(
                    f"{median(a['completed_clear_' + key] for a in g):.3f}" for key in COMPARISONS)
            _, fixed = summarize(group["all_clear"])
            n, varied = summarize(group["methods"])
            print(f"{i:02} | {n:2} | {fixed} | {varied}")


if __name__ == "__main__":
    data = audit()
    compare(data, read("results.json"))
    contrasts(data)
