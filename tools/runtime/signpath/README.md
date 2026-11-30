SignPath setup for `.github/workflows/runtime.yml` (docs/DECISIONS.md, D42).
Signing stays off until every step below is done.

1. Apply to the SignPath Foundation open-source program (signpath.org).
   Requirements: OSI license, public repository, MFA on GitHub and on
   SignPath for every team member, and the signing policy page
   (`docs/CODE_SIGNING.md`) linked from the README.
2. In the SignPath organization: add the predefined Trusted Build System
   "GitHub.com" and link it to the project.
3. In the project (slug, for example, `libfpv`): add the repository URL,
   two artifact configurations with these slugs and contents,
   `binaries` (`binaries.xml`) and `installer` (`installer.xml`), and a
   signing policy (for example `release-signing`) with the Foundation's
   certificate and manual approval.
   SignPath Foundation also wants the signed files' metadata enforced:
   product name `libfpv` (set in `src/shared/version.rc` and the
   installer) and the release's version. Add those restrictions to both
   artifact configurations in SignPath's editor.
4. In GitHub, Settings > Secrets and variables > Actions:
   - secret `SIGNPATH_API_TOKEN`: a CI user's API token, with submitter
     rights on the signing policy;
   - variables `SIGNPATH_ORGANIZATION_ID`, `SIGNPATH_PROJECT_SLUG`,
     `SIGNPATH_SIGNING_POLICY_SLUG`;
   - variable `SIGNPATH_ENABLED` = `true`, last.

Each release then waits in the sign-binaries and sign-installer jobs (up to
about 6 hours each) until the request is approved in SignPath.
