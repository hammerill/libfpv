#!/usr/bin/env python3
# Writes the list of libfpv's Recognized Supporters (the active patrons on a
# tier of at least MIN_CENTS a month) from Patreon into the README's
# Supporters section and src/client/overlay/supporters.h (the overlay's
# About tab). tools/bump-version.sh runs it when PATREON_TOKEN is set.
#   PATREON_TOKEN=<creator's access token> tools/patreon-supporters.py
# Nothing is written unless the whole list was fetched.
import json
import os
import sys
import urllib.parse
import urllib.request

MIN_CENTS = 500  # the 5 EUR/month tier and above, not the 1.50 one
API = "https://www.patreon.com/api/oauth2/v2"
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
README = os.path.join(ROOT, "README.md")
HEADER = os.path.join(ROOT, "src", "client", "overlay", "supporters.h")
BEGIN, END = "<!-- supporters -->", "<!-- /supporters -->"
NONE_MD = "_None for now. You can become the first one!_"


def get(url, token):
    req = urllib.request.Request(url, headers={
        "Authorization": "Bearer " + token,
        "User-Agent": "libfpv-bump-version",
    })
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def supporters(token):
    campaigns = get(API + "/campaigns", token)["data"]
    if len(campaigns) != 1:
        sys.exit(f"patreon: expected one campaign, got {len(campaigns)}")
    query = urllib.parse.urlencode({
        "include": "currently_entitled_tiers,user",
        "fields[member]": "patron_status,pledge_relationship_start",
        "fields[tier]": "amount_cents",
        "fields[user]": "vanity,first_name",
        "page[count]": "500",
    })
    url = f"{API}/campaigns/{campaigns[0]['id']}/members?{query}"
    found = []
    while url:
        page = get(url, token)
        included = page.get("included", [])
        cents = {t["id"]: t["attributes"].get("amount_cents") or 0
                 for t in included if t["type"] == "tier"}
        # their Patreon username (patreon.com/<vanity>), else their first
        # name: never the full name, which is often a real one
        names = {u["id"]: ((u["attributes"].get("vanity") or "").strip()
                           or (u["attributes"].get("first_name") or "").strip())
                 for u in included if u["type"] == "user"}
        for m in page["data"]:
            a = m["attributes"]
            user = (m["relationships"].get("user") or {}).get("data") or {}
            name = names.get(user.get("id"), "")
            if a.get("patron_status") != "active_patron" or not name:
                continue
            tiers = m["relationships"]["currently_entitled_tiers"]["data"]
            if any(cents.get(t["id"], 0) >= MIN_CENTS for t in tiers):
                found.append((a.get("pledge_relationship_start") or "", name))
        url = page.get("links", {}).get("next")
    return [name for _, name in sorted(found)]  # earliest pledge first


def join(names):  # "A", "A and B", "A, B and C"
    return names[0] if len(names) == 1 else ", ".join(names[:-1]) + " and " + names[-1]


def md_escape(s):
    return "".join("\\" + c if c in "\\`*_[]<>#|~" else c for c in s)


def c_escape(s):
    return s.replace("\\", "\\\\").replace('"', '\\"').replace("\n", " ")


def main():
    token = os.environ.get("PATREON_TOKEN", "")
    if not token:
        sys.exit("patreon: PATREON_TOKEN isn't set")
    names = supporters(token)

    text = join([md_escape(n) for n in names]) + "." if names else NONE_MD
    with open(README, encoding="utf-8") as f:
        readme = f.read()
    a, b = readme.find(BEGIN), readme.find(END)
    if a < 0 or b < a:
        sys.exit(f"patreon: no {BEGIN} ... {END} in {README}")
    readme = readme[:a + len(BEGIN)] + "\n" + text + "\n" + readme[b:]

    header = (
        "// Written by tools/patreon-supporters.py (run by tools/bump-version.sh):\n"
        "// don't edit by hand.\n"
        "// SPDX-License-Identifier: GPL-3.0-or-later OR MIT\n"
        "#pragma once\n\n"
        "// libfpv's Recognized Supporters on Patreon, the earliest first, as one\n"
        "// sentence (\"A, B and C.\"); empty while there are none.\n"
        f"static const char *const kSupporters = \"{c_escape(join(names) + '.') if names else ''}\";\n"
    )

    with open(README, "w", encoding="utf-8") as f:
        f.write(readme)
    with open(HEADER, "w", encoding="utf-8") as f:
        f.write(header)
    print(f"patreon: {len(names)} supporter(s)" + (": " + join(names) if names else ""))


if __name__ == "__main__":
    main()
