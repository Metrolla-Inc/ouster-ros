#!/usr/bin/env python3
"""Authorship check (Lane 5 F6, owner's ruling of 1 Dec 2026): no AI as an author.

The owner's rule (1 Dec 2026): anyone may author, open and merge pull requests; an AI must not be
the author. Any person's name and address pass; an AI or tool identity, an AI co-author, the
assistant markers and AI model or tool names in commit messages and pull request bodies fail.
(Until 1 Dec the rule also required one named identity on every commit and metadata field; that
part is gone.)

What it checks, for the commits in BASE..HEAD only (history already on the base branch is never
read, so old commits and upstream history do not fail it):

  1. Each commit's author and committer are not an AI or tool identity: an address at an AI
     vendor (anthropic.com, openai.com), an AI model or tool name (Claude, Codex, Copilot, ChatGPT,
     GPT, Gemini, ... ) in the name or the address, or a bot account ("[bot]", "-bot", "bot@")
     other than GitHub's own: the web-flow committer GitHub <noreply@github.com> and dependabot.
     A person is never named here: any human name and address pass.
     Upstream commits, when .ci/authorship_upstream.txt exists (driver forks): a commit whose
     author and committer both match a pattern there is upstream history brought in by a sync;
     only the assistant markers (rule 2b) are checked on those.
  2. Each commit message has
       a. no "Co-authored-by:" trailer naming an AI or tool identity (rule 1's test; a person as
          co-author is fine) and no line starting "Generated with";
       b. no assistant marker: "noreply@anthropic.com", "Claude-Session:", "claude.ai/code/session".
  3. Lines the range adds to metadata files (package.xml, setup.py, setup.cfg, pyproject.toml,
     package.json, Cargo.toml, debian/control, debian/changelog, AUTHORS/CONTRIBUTORS/MAINTAINERS)
     name no AI or tool identity in author/maintainer fields (any person or company passes).
  4. Lines the range adds to any tracked file carry no assistant byline marker (rule 2b's markers
     and "Generated with [Claude").
  6. No new commit message and no pull request body names an AI model or tool (F8): Fable, Codex,
     Claude, Opus, Sonnet, Haiku, DeepSeek, GPT (GPT-4, ChatGPT, ...), Gemini, also in "Model: ..."
     or "Built by ..." lines. Whole words, case-insensitive, in prose only (commit messages and the
     pull request body, never source files). Allowed: text in `code spans` or fenced code blocks, a
     word that is part of a file name, path or identifier (CLAUDE.md, .claude/, a host such as
     name-offload, fable_audit), and "Opus" as the audio codec ("Opus codec", "Opus audio", ...).
     Upstream commits in a fork (rule 1's exception) are not checked for it.
  5. No tracked file at HEAD, and no new commit message, contains a personal address of the owner
     (the work identity above is the only one to use). The address is held here only as a sha256
     of its normalised form (lower case; for the webmail domain, dots and any +tag in the local
     part removed), so this file never names it; every e-mail-like token is normalised, hashed and
     compared, and a finding prints the file and line only, never the token.

Usage:
  python3 .ci/authorship_check.py --base <rev> --head <rev>   # a pull request: base.sha..head.sha
  python3 .ci/authorship_check.py --branch-only                # a push: commits on no other branch
  python3 .ci/authorship_check.py --self-test
  add --json for machine output.
  The pull request body is read from the environment variable PR_BODY (the workflow passes
  github.event.pull_request.body; --body-env NAME picks another variable, --body-file PATH a file).
  An empty or missing body is not an error: there is nothing to check.
Exit codes: 0 clean, 1 a finding (or an error).
Standard library only.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

GITHUB_COMMITTER_EMAIL = "noreply@github.com"
UPSTREAM_FILE = ".ci/authorship_upstream.txt"
GRANDFATHER_FILE = ".ci/authorship_grandfathered.txt"
SELF_PATHS = {".ci/authorship_check.py", ".ci/authorship_upstream.txt", ".ci/authorship_grandfathered.txt"}


def is_self(path: str) -> bool:
    """This check's own files, at the root or vendored under a component (e.g. src/*/.ci/)."""
    return path in SELF_PATHS or any(path.endswith("/" + p) for p in SELF_PATHS)
# sha256 of the owner's personal address, normalised by normalise_email(). Never the address.
PERSONAL_SHA256 = {"6039027f5058f63b912bf9e253d5a61484237724ebda1c4e6edbc4294bd3936f"}

# Written split so this file never contains the markers it looks for.
_AT = "@"
ASSISTANT_MARKERS = [
    re.compile(r"noreply" + _AT + r"anthropic\.com", re.I),
    re.compile(r"^\s*claude" + r"-session\s*:", re.I | re.M),
    re.compile(r"claude\.ai/code/" + r"session", re.I),
    re.compile(r"generated with \[?" + r"claude", re.I),
]
TRAILER_COAUTHOR = re.compile(r"^\s*co-authored" + r"-by\s*:", re.I | re.M)
LINE_GENERATED = re.compile(r"^\W{0,4}\s*generated" + r" with\b", re.I | re.M)

# F8: AI model and tool names in prose (commit messages, the pull request body).
AI_MODEL_MENTION = re.compile(
    r"(?<![\w./\\-])(?:fable|codex|claude|opus|sonnet|haiku|deep-?seek|chat-?gpt|gpt(?:-?\d[\w.]*)?|gemini)"
    r"(?![\w/\\]|[.\-_][A-Za-z0-9])", re.I)
AI_ALLOWED_AFTER = re.compile(r"\s+(?:codec|audio|encoder|decoder|encoding|decoding|stream|bitrate|frames?|packets?)\b",
                              re.I)
FENCE = re.compile(r"^\s*(```|~~~)")
CODE_SPAN = re.compile(r"`[^`\n]*`")


# Rule 1: AI and tool identities (author, committer, co-author, metadata author fields).
AI_VENDOR_DOMAIN = re.compile(r"(?:^|[@.])(?:anthropic\.com|openai\.com)$", re.I)
AI_IDENTITY_WORD = re.compile(
    r"(?<![a-z0-9])(?:claude|anthropic|openai|chat-?gpt|gpt(?:-?\d[\w.]*)?|codex|copilot|gemini|"
    r"deep-?seek|fable|opus|sonnet|haiku|devin)(?![a-z0-9])", re.I)
BOT_IDENTITY = re.compile(r"\[bot\]|(?<![a-z0-9])bot(?![a-z0-9])|-bot\b", re.I)
# GitHub's own: the web-flow committer, and dependabot (owner, 1 Dec 2026).
ALLOWED_BOTS = re.compile(r"^dependabot(?:\[bot\])?$|^\d+\+dependabot\[bot\]" + "@" + r"users\.noreply\.github\.com$|"
                          r"^github$|^noreply" + "@" + r"github\.com$|^web-flow$", re.I)


def ai_identity(name: str, email: str) -> str | None:
    """Why NAME <EMAIL> is an AI or tool identity, or None for a person (any name passes)."""
    name, email = (name or "").strip(), (email or "").strip().lower()
    if ALLOWED_BOTS.search(name) or ALLOWED_BOTS.search(email):
        return None
    domain = email.rpartition("@")[2]
    if domain and AI_VENDOR_DOMAIN.search(domain):
        return f"an AI vendor address ({domain})"
    for value in (name, email.rpartition("@")[0]):
        m = AI_IDENTITY_WORD.search(value.replace(".", " ").replace("_", " "))
        if m:
            return f"names an AI model or tool ({m.group(0)!r})"
        if BOT_IDENTITY.search(value):
            return "a bot account (only GitHub's web-flow and dependabot are allowed)"
    return None


def ai_mentions(text: str) -> list[tuple[int, str]]:
    """(line number, word) for every AI model or tool name in TEXT used as prose (rule 6)."""
    out: list[tuple[int, str]] = []
    in_fence = False
    for n, line in enumerate((text or "").splitlines(), 1):
        if FENCE.match(line):
            in_fence = not in_fence
            continue
        if in_fence:
            continue
        prose = CODE_SPAN.sub(lambda m: " " * len(m.group(0)), line)
        for m in AI_MODEL_MENTION.finditer(prose):
            if m.group(0).lower() == "opus" and AI_ALLOWED_AFTER.match(prose, m.end()):
                continue
            out.append((n, m.group(0)))
    return out


def check_body(body: str | None) -> list[dict]:
    """Rule 6 on the pull request body, plus rule 2's assistant markers and co-author trailers."""
    body = body or ""
    found = [{"file": "(pull request body)", "line": n, "rule": "ai-model-mention",
              "detail": f"names an AI model or tool: {w!r}"} for n, w in ai_mentions(body)]
    for pat in ASSISTANT_MARKERS:
        m = pat.search(body)
        if m:
            found.append({"file": "(pull request body)", "line": body.count("\n", 0, m.start()) + 1,
                          "rule": "assistant-marker", "detail": m.group(0).strip()})
    for m in TRAILER_PERSON.finditer(body):
        why = ai_identity(m.group(1), m.group(2))
        if why:
            found.append({"file": "(pull request body)", "line": body.count("\n", 0, m.start()) + 1,
                          "rule": "co-author-trailer", "detail": f"{m.group(0).strip()}: {why}"})
    return found

META_NAMES = {
    "package.xml", "setup.py", "setup.cfg", "pyproject.toml", "package.json", "cargo.toml",
}
META_PATTERNS = [
    re.compile(r"(^|/)debian/(control|changelog)$"),
    re.compile(r"(^|/)(authors|contributors|maintainers)([._-][^/]*)?$", re.I),
]

EMAIL_RE = re.compile(r"[A-Za-z0-9._%+-]+" + _AT + r"[A-Za-z0-9.-]+\.[A-Za-z]{2,}|[A-Za-z0-9._%+-]+" + _AT + r"[A-Za-z0-9-]+")


def normalise_email(token: str) -> str:
    local, _, domain = token.strip().lower().partition("@")
    local = local.split("+", 1)[0]
    if domain in ("gmail.com", "googlemail.com"):
        local = local.replace(".", "")
        domain = "gmail.com"
    return f"{local}@{domain}"


def is_personal(token: str, hashes: set[str]) -> bool:
    import hashlib
    return hashlib.sha256(normalise_email(token).encode()).hexdigest() in hashes


def git(*args: str, cwd: str | None = None, check: bool = True) -> str:
    r = subprocess.run(["git", *args], cwd=cwd, capture_output=True, text=True)
    if check and r.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)}: {r.stderr.strip()}")
    return r.stdout


def is_meta(path: str) -> bool:
    base = path.rsplit("/", 1)[-1].lower()
    if base in META_NAMES:
        return True
    return any(p.search(path) for p in META_PATTERNS)


def load_upstream(cwd: str | None) -> list[re.Pattern]:
    p = Path(cwd or ".") / UPSTREAM_FILE
    if not p.exists():
        return []
    out = []
    for line in p.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if line and not line.startswith("#"):
            out.append(re.compile(line, re.I))
    return out


def matches_any(value: str, pats: list[re.Pattern]) -> bool:
    return any(p.search(value) for p in pats)


def load_grandfathered(cwd: str | None) -> set[str]:
    """Commits let through as they are: every commit reachable from a full sha listed in
    .ci/authorship_grandfathered.txt (one per line, # comments). A sha this clone does not have is
    ignored. Only history that already exists can be listed: a new commit has a new sha."""
    p = Path(cwd or ".") / GRANDFATHER_FILE
    if not p.exists():
        return set()
    out: set[str] = set()
    for line in p.read_text(encoding="utf-8").splitlines():
        tip = line.split("#", 1)[0].strip()
        if re.fullmatch(r"[0-9a-f]{40}", tip) and subprocess.run(
                ["git", "cat-file", "-e", f"{tip}^{{commit}}"], cwd=cwd, capture_output=True).returncode == 0:
            out.update(git("rev-list", tip, cwd=cwd).split())
    return out


TRAILER_PERSON = re.compile(r"co-authored" + r"-by\s*:\s*(.*?)\s*<([^>]*)>", re.I)


# ---------------------------------------------------------------- commits

def commits_in_range(base: str, head: str, cwd: str | None) -> list[str]:
    out = git("rev-list", "--reverse", f"{base}..{head}", cwd=cwd)
    return [c for c in out.split() if c]


def commits_on_branch_only(head: str, cwd: str | None) -> list[str]:
    """Commits reachable from HEAD and from no other remote branch or tag (a push)."""
    current = os.environ.get("GITHUB_REF_NAME", "")
    refs = git("for-each-ref", "--format=%(refname)", "refs/remotes", "refs/tags", cwd=cwd).split()
    others = [r for r in refs if not r.endswith("/HEAD") and r != f"refs/remotes/origin/{current}"]
    if not others:
        return []
    out = git("rev-list", "--reverse", head, "--not", *others, cwd=cwd)
    return [c for c in out.split() if c]


def check_commit(sha: str, upstream: list[re.Pattern], cwd: str | None,
                 personal: set[str] = PERSONAL_SHA256) -> list[dict]:
    fmt = "%an%x00%ae%x00%cn%x00%ce%x00%P%x00%B"
    an, ae, cn, ce, parents, body = git("show", "-s", f"--format={fmt}", sha, cwd=cwd).split("\x00", 5)
    nparents = len(parents.split())
    short = sha[:10]
    found: list[dict] = []

    def add(rule: str, detail: str) -> None:
        found.append({"commit": short, "rule": rule, "detail": detail})

    for pat in ASSISTANT_MARKERS:
        m = pat.search(body)
        if m:
            add("assistant-marker", f"message contains {m.group(0).strip()!r}")
    if any(is_personal(t, personal) for t in EMAIL_RE.findall(body)):
        add("personal-address", "message contains the owner's personal address (hashed match)")
    github_made = ce.strip().lower() == GITHUB_COMMITTER_EMAIL
    upstream_commit = bool(upstream) and matches_any(f"{an} <{ae}>", upstream) and (
        github_made or matches_any(f"{cn} <{ce}>", upstream))
    if upstream_commit:
        return found
    for n, w in ai_mentions(body):
        add("ai-model-mention", f"message line {n} names an AI model or tool: {w!r}")
    for m in TRAILER_COAUTHOR.finditer(body):
        line = body[body.rfind("\n", 0, m.end()) + 1:].splitlines()[0].strip()  # the trailer's own line
        who = TRAILER_PERSON.search(line)
        why = ai_identity(who.group(1), who.group(2)) if who else ai_identity(line.split(":", 1)[-1], "")
        if why:
            add("co-author-trailer", f"{line}: {why}")
    for m in LINE_GENERATED.finditer(body):
        line = body[m.start():].splitlines()[0].strip()
        add("generated-with-line", line)
    why = ai_identity(an, ae)
    if why:
        add("author", f"{an} <{ae}>: {why}")
    why = None if github_made else ai_identity(cn, ce)
    if why:
        add("committer", f"{cn} <{ce}>: {why}")
    return found


# ---------------------------------------------------------------- added lines

def added_lines(base: str, head: str, cwd: str | None) -> list[tuple[str, int, str]]:
    out = git("diff", "--no-color", "--no-ext-diff", "-U0", "--no-renames", f"{base}...{head}", cwd=cwd)
    path = None
    lineno = 0
    res = []
    for line in out.splitlines():
        if line.startswith("+++ "):
            p = line[4:]
            path = None if p == "/dev/null" else p[2:] if p.startswith("b/") else p
        elif line.startswith("@@"):
            m = re.search(r"\+(\d+)", line)
            lineno = int(m.group(1)) if m else 0
        elif line.startswith("+") and path is not None:
            res.append((path, lineno, line[1:]))
            lineno += 1
    return res


AUTHOR_FIELD_PATTERNS = [
    # package.xml
    re.compile(r"<(maintainer|author)\b([^>]*)>([^<]*)</\1>", re.I),
    # debian/control, debian/changelog sign-off
    re.compile(r"^(Maintainer|Uploaders)\s*:\s*(.*)$", re.I),
    re.compile(r"^-- (.+?<[^>]*>)"),
    # setup.py / setup.cfg
    re.compile(r"\b(author|maintainer)(_email)?\s*[=:]\s*['\"]?([^'\",]*)", re.I),
    # pyproject / package.json / Cargo.toml
    re.compile(r"\b(authors|maintainers|contributors|author)\b[\"']?\s*[=:]\s*(.*)$", re.I),
    re.compile(r"\{\s*name\s*=\s*\"([^\"]*)\"(?:\s*,\s*email\s*=\s*\"([^\"]*)\")?", re.I),
    re.compile(r"\"(name|email)\"\s*:\s*\"([^\"]*)\""),
]


def check_meta_line(path: str, text: str, upstream: list[re.Pattern]) -> str | None:
    s = text.strip()
    if not s or s.startswith(("<!--", "#", "//")):
        return None
    base = path.rsplit("/", 1)[-1].lower()
    line_emails = EMAIL_RE.findall(s)
    if upstream and line_emails and all(matches_any(f"<{e}>", upstream) for e in line_emails):
        return None  # an upstream maintainer's own line (a fork sync)
    authorsfile = bool(META_PATTERNS[1].search(path))
    relevant = authorsfile or any(p.search(s) for p in AUTHOR_FIELD_PATTERNS[:6])
    if base == "package.json" and re.search(r"\"(name|email)\"\s*:", s):
        # only inside an author/contributors/maintainers object; flag the email form only
        relevant = bool(EMAIL_RE.search(s))
    if not relevant:
        return None
    if base == "setup.cfg" and not re.match(r"\s*(author|maintainer)(_email)?\s*=", s, re.I):
        return None
    if base == "pyproject.toml" and not re.search(r"\b(authors|maintainers)\b|\{\s*name\s*=", s, re.I):
        return None
    if base in ("setup.py",) and not re.search(r"\b(author|maintainer)(_email)?\s*=", s, re.I):
        return None
    for e in EMAIL_RE.findall(s):
        why = ai_identity("", e)
        if why:
            return f"author/maintainer address {e.lower()}: {why}"
    text = EMAIL_RE.sub(" ", s)
    for m in re.finditer(r"<(?:maintainer|author)\b[^>]*>([^<]*)</|\b(?:author|maintainer|name)s?\s*[\"']?\s*[=:]\s*[\[{]?\s*['\"]([^'\"]*)['\"]|"
                         r"^(?:Maintainer|Uploaders)\s*:\s*([^<]*)|^-- ([^<]*)<", text, re.I):
        value = next((g for g in m.groups() if g), "").strip()
        why = ai_identity(value, "") if value else None
        if why:
            return f"author/maintainer {value!r}: {why}"
    if authorsfile:
        why = ai_identity(text, "")
        if why:
            return f"authors file entry {s[:60]!r}: {why}"
    return None


def check_added(base: str, head: str, upstream: list[re.Pattern], cwd: str | None) -> list[dict]:
    found = []
    for path, lineno, text in added_lines(base, head, cwd):
        if is_self(path) or path.startswith(".ci/tests/authorship"):
            continue
        for pat in ASSISTANT_MARKERS:
            m = pat.search(text)
            if m:
                found.append({"file": path, "line": lineno, "rule": "assistant-marker",
                              "detail": m.group(0).strip()})
                break
        if is_meta(path):
            why = check_meta_line(path, text, upstream)
            if why:
                found.append({"file": path, "line": lineno, "rule": "metadata-author", "detail": why})
    return found


def check_tree(head: str, cwd: str | None, personal: set[str] = PERSONAL_SHA256) -> list[dict]:
    """Every tracked file at HEAD: no e-mail-like token that hashes to a personal address."""
    r = subprocess.run(["git", "grep", "-I", "-n", "-o", "-E", "[A-Za-z0-9._%+-]+@[A-Za-z0-9.-]+", head, "--"],
                       cwd=cwd, capture_output=True, text=True)
    found = []
    for line in r.stdout.splitlines():
        parts = line.split(":", 3)  # rev:path:line:token
        if len(parts) != 4 or is_self(parts[1]):
            continue
        if is_personal(parts[3], personal):
            found.append({"file": parts[1], "line": int(parts[2]), "rule": "personal-address",
                          "detail": "the owner's personal address (hashed match); use the work identity"})
    return found


# ---------------------------------------------------------------- main

def run(base: str | None, head: str, branch_only: bool, cwd: str | None = None,
        personal: set[str] = PERSONAL_SHA256, body: str | None = None) -> dict:
    upstream = load_upstream(cwd)
    if branch_only:
        commits = commits_on_branch_only(head, cwd)
        base = f"{commits[0]}^" if commits else head
        if commits and not git("rev-parse", "-q", "--verify", f"{commits[0]}^", cwd=cwd, check=False).strip():
            base = git("hash-object", "-t", "tree", "/dev/null", cwd=cwd).strip()
    else:
        commits = commits_in_range(base, head, cwd)
    old = load_grandfathered(cwd)
    findings = []
    for c in commits:
        if c in old:
            continue  # history from before the rule (.ci/authorship_grandfathered.txt)
        findings += check_commit(c, upstream, cwd, personal)
    if commits:
        findings += check_added(base, head, upstream, cwd)
    findings += check_tree(head, cwd, personal)
    findings += check_body(body)
    return {"base": base, "head": head, "commits": len(commits), "findings": findings}


def report(res: dict, as_json: bool) -> int:
    if as_json:
        print(json.dumps(res, indent=2))
    else:
        print(f"authorship check: {res['commits']} new commit(s) in {res['base']}..{res['head']}")
        for f in res["findings"]:
            where = f.get("commit") or f"{f['file']}:{f['line']}"
            print(f"  FAIL {where}: {f['rule']}: {f['detail']}")
        if res["findings"]:
            print(f"{len(res['findings'])} finding(s). Rule: no AI or tool identity as author, committer, "
                  "co-author or metadata author; no generated-with lines or assistant markers; "
                  "no AI model or tool named in commit messages or the pull request body.")
        else:
            print("ok")
    return 1 if res["findings"] else 0


# ---------------------------------------------------------------- self-test

def self_test() -> int:
    def ident(name, email, cname=None, cemail=None):
        return {"GIT_AUTHOR_NAME": name, "GIT_AUTHOR_EMAIL": email,
                "GIT_COMMITTER_NAME": cname or name, "GIT_COMMITTER_EMAIL": cemail or email}
    ok_id = ident("Ann Example", "ann" + _AT + "example.org")
    other = {"GIT_AUTHOR_NAME": "Someone Else", "GIT_AUTHOR_EMAIL": "someone" + _AT + "example.com",
             "GIT_COMMITTER_NAME": "Someone Else", "GIT_COMMITTER_EMAIL": "someone" + _AT + "example.com"}
    gh_merge = {"GIT_AUTHOR_NAME": "Owner Web", "GIT_AUTHOR_EMAIL": "owner" + _AT + "example.org",
                "GIT_COMMITTER_NAME": "GitHub", "GIT_COMMITTER_EMAIL": GITHUB_COMMITTER_EMAIL}
    failures = []
    import hashlib
    fake = "Personal.Test+x" + _AT + "gmail.com"  # normalises to personaltest at the webmail domain
    test_personal = {hashlib.sha256(normalise_email(fake).encode()).hexdigest()}

    with tempfile.TemporaryDirectory() as d:
        def g(*a, env=None):
            e = dict(os.environ, GIT_CONFIG_GLOBAL="/dev/null", GIT_CONFIG_SYSTEM="/dev/null",
                     **(env or ok_id))
            r = subprocess.run(["git", *a], cwd=d, env=e, capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(r.stderr)
            return r.stdout.strip()

        def commit(msg, files=None, env=None):
            for name, content in (files or {"f.txt": msg}).items():
                p = Path(d, name)
                p.parent.mkdir(parents=True, exist_ok=True)
                p.write_text(content)
                g("add", name, env=env)
            g("commit", "-q", "-m", msg, env=env)
            return g("rev-parse", "HEAD")

        def expect(label, base, head, rules):
            res = run(base, head, False, cwd=d, personal=test_personal)
            got = sorted({f["rule"] for f in res["findings"]})
            if got != sorted(rules):
                failures.append(f"{label}: expected {sorted(rules)}, got {got} {res['findings']}")

        g("init", "-q", "-b", "main")
        # upstream history on main with other authors and trailers: never read
        commit("old upstream work\n\nCo-authored" + "-by: X <x" + _AT + "y.z>", env=other)
        main = commit("old owner work", env=ok_id)

        g("checkout", "-q", "-b", "good")
        commit("good change", {"a.txt": "a"})
        commit("metadata ok", {"pkg/package.xml":
               '<package><maintainer email="ann' + _AT + 'example.org">Ann Example</maintainer></package>\n'})
        expect("clean branch", main, "HEAD", [])
        commit("vendored copy of the check", {"src/comp/.ci/authorship_check.py":
               "# rule text: Generated" + " with [Claude\n"})
        expect("a vendored copy of the check is not read", main, "HEAD", [])

        # GitHub merge commit ("Update branch") with the owner's web identity
        g("checkout", "-q", "main")
        commit("main moves on", {"m.txt": "m"}, env=ok_id)
        g("checkout", "-q", "good")
        g("merge", "-q", "--no-ff", "-m", "Merge branch 'main' into good", "main", env=gh_merge)
        expect("github merge commit", main, "HEAD", [])

        g("checkout", "-q", "-b", "bad-trailer", "good")
        commit("bad\n\nCo-Authored" + "-By: Claude <noreply" + _AT + "anthropic.com>", {"b.txt": "b"})
        expect("co-author trailer", "good", "HEAD", ["ai-model-mention", "assistant-marker", "co-author-trailer"])

        g("checkout", "-q", "-b", "bad-generated", "good")
        commit("bad\n\n\U0001F916 Generated" + " with [Claude Code](https://example.invalid)", {"c.txt": "c"})
        expect("generated-with line", "good", "HEAD", ["ai-model-mention", "assistant-marker", "generated-with-line"])

        # 1 Dec 2026: any person may author; an AI or tool identity may not.
        g("checkout", "-q", "-b", "human-author", "good")
        commit("someone else", {"d.txt": "d"}, env=other)
        expect("another person as author and committer passes", "good", "HEAD", [])
        commit("pair work\n\nCo-authored" + "-by: Bob Person <bob" + _AT + "example.com>", {"d2.txt": "d"})
        expect("a person as co-author passes", "good", "HEAD", [])

        g("checkout", "-q", "-b", "web-edit", "good")
        commit("web edit, not a merge", {"e.txt": "e"}, env=gh_merge)
        expect("github web-flow committer, a person as author", "good", "HEAD", [])

        ai_ids = [
            ("Claude", "noreply" + _AT + "anthropic.com"),
            ("Claude Code", "agent" + _AT + "example.com"),
            ("Codex", "codex" + _AT + "openai.com"),
            ("GitHub Copilot", "copilot" + _AT + "example.com"),
            ("Deploy", "chatgpt-agent" + _AT + "example.com"),
            ("github-actions[bot]", "41898282+github-actions[bot]" + _AT + "users.noreply.github.com"),
            ("release-bot", "release-bot" + _AT + "example.com"),
        ]
        for i, (n, e) in enumerate(ai_ids):
            g("checkout", "-q", "-b", f"ai-author-{i}", "good")
            commit("change", {f"ai{i}.txt": "x"}, env=ident(n, e))
            expect(f"AI or tool identity {n} <{e}> as author and committer", "good", "HEAD", ["author", "committer"])
        g("checkout", "-q", "-b", "ai-committer-only", "good")
        commit("change", {"aic.txt": "x"}, env=ident("Ann Example", "ann" + _AT + "example.org", "Claude",
                                                    "noreply" + _AT + "anthropic.com"))
        expect("AI committer, person as author", "good", "HEAD", ["committer"])
        g("checkout", "-q", "-b", "dependabot", "good")
        commit("bump x", {"dep.txt": "x"}, env=ident("dependabot[bot]",
               "49699333+dependabot[bot]" + _AT + "users.noreply.github.com"))
        expect("dependabot passes", "good", "HEAD", [])
        g("checkout", "-q", "-b", "ai-coauthor", "good")
        commit("pair\n\nCo-authored" + "-by: GitHub Copilot <copilot" + _AT + "example.com>", {"co.txt": "c"})
        expect("an AI co-author fails", "good", "HEAD", ["co-author-trailer"])

        g("checkout", "-q", "-b", "human-meta", "good")
        commit("metadata", {"x/package.xml":
               '<package><maintainer email="you' + _AT + 'example.com">You</maintainer></package>\n',
               "x/setup.py": "setup(\n    name='copilot_tools',\n    maintainer='Someone',\n    maintainer_email='s"
               + _AT + "x.io',\n)\n",
               "debian/control": "Source: x\nMaintainer: Metrolla Inc <support" + _AT + "metrolla.com>\n"})
        expect("metadata naming people or a company passes", "good", "HEAD", [])
        g("checkout", "-q", "-b", "bad-meta", "good")
        commit("metadata", {"y/package.xml":
               '<package><maintainer email="noreply' + _AT + 'anthropic.com">Someone</maintainer>\n'
               '<author>Claude</author></package>\n',
               "y/setup.py": "setup(\n    author='GitHub Copilot',\n    author_email='c" + _AT + "openai.com',\n)\n",
               "y/pyproject.toml": 'authors = [{ name = "Codex", email = "dev' + _AT + 'example.com" }]\n',
               "debian/control": "Source: x\nMaintainer: Team <team" + _AT + "x.io>\nUploaders: build-bot <b"
               + _AT + "x.io>\n"})
        expect("metadata naming an AI or a bot", "good", "HEAD", ["assistant-marker", "metadata-author"])
        res = run("good", "HEAD", False, cwd=d)
        if len([f for f in res["findings"] if f["rule"] == "metadata-author"]) != 6:
            failures.append(f"AI metadata authors: expected 6 findings, got {res['findings']}")

        g("checkout", "-q", "-b", "bad-personal", "good")
        commit("doc", {"docs/owner.md": "Owner: P (personaltest" + _AT + "GMail.com)\n"})
        expect("personal address in a tracked file", "good", "HEAD", ["personal-address"])
        g("checkout", "-q", "-b", "bad-personal-old", "good~1")
        commit("doc", {"docs/owner.md": "Owner: P (p.e.r.sonaltest+y" + _AT + "gmail.com)\n"})
        g("checkout", "-q", "good")
        g("merge", "-q", "--no-ff", "-m", "merge", "bad-personal-old")
        expect("personal address already on a branch is still found at HEAD", "good~1", "HEAD", ["personal-address"])
        g("reset", "-q", "--hard", "HEAD~1")
        if normalise_email("A.B+c" + _AT + "GoogleMail.com") != "ab" + _AT + "gmail.com":
            failures.append("normalise_email")

        g("checkout", "-q", "-b", "bad-vendored-file", "good")
        commit("vendored file", {"src/comp/notes.md": "Generated" + " with [Claude Code](https://example.invalid)\n"})
        expect("marker in a vendored file", "good", "HEAD", ["assistant-marker"])

        g("checkout", "-q", "-b", "grandfathered", "good")
        old_ai = commit("old agent commit", {"gf.txt": "g"}, env=ident("Claude", "noreply" + _AT + "anthropic.com"))
        commit("list it", {GRANDFATHER_FILE: old_ai + "  # before the rule\n"})
        expect("grandfathered history", "good", "HEAD", [])

        g("checkout", "-q", "-b", "bad-byline", "good")
        commit("doc", {"docs/x.md": "text\n\U0001F916 Generated" + " with [Claude Code](https://x)\n"})
        expect("byline in a file", "good", "HEAD", ["assistant-marker"])

        # upstream sync in a fork: allowed by .ci/authorship_upstream.txt
        g("checkout", "-q", "-b", "fork-sync", "good")
        commit("allow upstream", {UPSTREAM_FILE: r"@example\.com>$" + "\n"})
        base_sync = g("rev-parse", "HEAD")
        commit("upstream fix\n\nCo-authored" + "-by: Y <y" + _AT + "example.com>", {"u.txt": "u"}, env=other)
        expect("upstream commit allowed", base_sync, "HEAD", [])
        commit("upstream with marker\n\nCo-authored" + "-by: C <noreply" + _AT + "anthropic.com>",
               {"u2.txt": "u"}, env=other)
        expect("upstream commit, assistant marker still fails", base_sync, "HEAD", ["assistant-marker"])

    # F8 rule 6: AI model and tool names in commit messages and the pull request body
    names = ["Fable", "Codex", "Claude", "Opus", "Sonnet", "Haiku", "DeepSeek", "GPT", "GPT-4o", "ChatGPT", "Gemini"]
    for w in names:
        if len(ai_mentions(f"Built by {w}, reviewed")) != 1:
            failures.append(f"ai-model-mention: {w!r} in prose not found")
    prose_cases = [("Model: Opus", 1), ("Built by Codex (Lane 6), reviewed by the coordinator.", 1),
                   ("model OPUS subagent", 1), ("a fable audit", 1), ("claude code", 1), ("(gpt-5)", 1),
                   ("Update CLAUDE.md and .claude/settings", 0), ("ran on claude-offload", 0),
                   ("tests/test_fable_audit.py", 0), ("see `Claude` in the code", 0),
                   ("```\nclaude --print\n```", 0), ("Opus codec at 48 kHz", 0), ("opus audio stream", 0),
                   ("opuscule, haikus, sonnets", 0), ("gPTP time sync", 0), ("", 0),
                   ("Model: Hesai XT32", 0), ("Built by GitHub Actions", 0)]
    for text, want in prose_cases:
        got = len(ai_mentions(text))
        if got != want:
            failures.append(f"ai-model-mention: {text!r}: {got} finding(s), want {want}")
    if check_body(None) or check_body("") or len(check_body("Done.\n\nModel: Sonnet.")) != 1 or \
            [f["rule"] for f in check_body("Done.\n\nhttps://" + "claude.ai/code/" + "session_x")] != ["assistant-marker"]:
        failures.append("ai-model-mention: pull request body (empty body, or one mention)")
    if check_body("Pairing.\n\nCo-authored" + "-by: Bob Person <bob" + _AT + "example.com>") or \
            [f["rule"] for f in check_body("x\n\nCo-authored" + "-by: Codex <c" + _AT + "openai.com>")] \
            != ["ai-model-mention", "co-author-trailer"]:
        failures.append("pull request body co-author: a person passes, an AI fails")
    with tempfile.TemporaryDirectory() as d2:
        def g2(*a):
            e = dict(os.environ, GIT_CONFIG_GLOBAL="/dev/null", GIT_CONFIG_SYSTEM="/dev/null", **ok_id)
            r = subprocess.run(["git", *a], cwd=d2, env=e, capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(r.stderr)
            return r.stdout.strip()
        g2("init", "-q", "-b", "main")
        g2("commit", "-q", "--allow-empty", "-m", "base")
        g2("commit", "-q", "--allow-empty", "-m", "feature\n\nBuilt by Codex, model Opus.")
        got = sorted({f["rule"] for f in run("HEAD~1", "HEAD", False, cwd=d2, personal=test_personal)["findings"]})
        if got != ["ai-model-mention"]:
            failures.append(f"ai-model-mention in a commit message: got {got}")
        g2("commit", "-q", "--allow-empty", "-m", "clean change (Opus codec, CLAUDE.md)")
        res = run("HEAD~1", "HEAD", False, cwd=d2, personal=test_personal, body="Fixes the thing.")
        if res["findings"]:
            failures.append(f"clean commit and body: got {res['findings']}")
        res = run("HEAD~1", "HEAD", False, cwd=d2, personal=test_personal, body="Fixes it.\n\nModel: Fable.")
        if [f["rule"] for f in res["findings"]] != ["ai-model-mention"]:
            failures.append(f"model named in the pull request body: got {res['findings']}")

    for f in failures:
        print("SELF-TEST FAIL:", f)
    print("self-test:", "ok" if not failures else f"{len(failures)} failure(s)")
    return 1 if failures else 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--base", help="base revision (a pull request's base sha)")
    ap.add_argument("--head", default="HEAD", help="head revision (default HEAD)")
    ap.add_argument("--branch-only", action="store_true",
                    help="check the commits on HEAD that no other remote branch or tag has (a push)")
    ap.add_argument("--json", action="store_true")
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--body-env", default="PR_BODY",
                    help="environment variable holding the pull request body (default PR_BODY; empty: skipped)")
    ap.add_argument("--body-file", help="read the pull request body from this file instead")
    a = ap.parse_args(argv)
    if a.self_test:
        return self_test()
    if not a.base and not a.branch_only:
        ap.error("give --base (pull request) or --branch-only (push)")
    try:
        if a.body_file:
            body = Path(a.body_file).read_text(encoding="utf-8")
        else:
            body = os.environ.get(a.body_env or "PR_BODY", "")
        res = run(a.base, a.head, a.branch_only, body=body)
    except (RuntimeError, OSError) as e:
        print(f"authorship check: error: {e}", file=sys.stderr)
        return 1
    return report(res, a.json)


if __name__ == "__main__":
    sys.exit(main())
