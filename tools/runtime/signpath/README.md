SignPath setup for `.github/workflows/runtime.yml` (docs/DECISIONS.md, D42).
Signing stays off until `SIGNPATH_ENABLED` is `true`. The SignPath
Foundation accepted libfpv in December 2026; what is left goes in this order.

## 1. The organization

1. Create the SignPath account, accept the organization's invitation with
   it, and only then confirm the CI user's email address. Turn on MFA on
   SignPath and on GitHub (the Foundation requires both).
2. Add the predefined Trusted Build System "GitHub.com" to the organization
   and link it to the project.
3. In the project (slug, for example, `libfpv`): add the repository URL, and
   two artifact configurations with these slugs and contents: `binaries`
   (`binaries.xml`) and `installer` (`installer.xml`). Both are for the ZIP
   GitHub makes of an artifact.

Both configurations take the parameter `version`, which the workflow passes.
`binaries` refuses a file whose product name isn't `libfpv` or whose product
version isn't exactly that one (the Foundation's terms); the files get them
from `src/shared/version.rc`. `installer` can't: Inno Setup pads the
installer's version strings with spaces, and SignPath compares them as they
are, so it only pins the file name to the version. `verify-signatures`
checks the installer's name and version, trimmed, after signing. When one of
the XML files changes here, paste it into SignPath again.

## 2. A test-signed run

In GitHub, Settings > Secrets and variables > Actions:

- secret `SIGNPATH_API_TOKEN`: the CI user's API token, with submitter
  rights on the signing policies;
- variables `SIGNPATH_ORGANIZATION_ID`, `SIGNPATH_PROJECT_SLUG`, and
  `SIGNPATH_SIGNING_POLICY_SLUG` with the slug of the policy that uses the
  self-signed test certificate;
- variable `SIGNPATH_ENABLED` = `true`, last.

Then run the Runtime workflow by hand (Actions > Runtime > Run workflow) with
"publish" off, and approve the requests in SignPath if the policy asks. The
`verify-signatures` job warns that the certificate isn't trusted; everything
else should pass.

The same job fails, and nothing is published, when a release would carry the
test certificate. To release before the production certificate is there, set
`SIGNPATH_ENABLED` to `false` for that release: it goes out unsigned, with
the notes saying so. A version that was blocked can be released later by
running the workflow by hand with "publish" on.

## 3. The production certificate

Tell SignPath the test run works. They review the setup and import the real
certificate. Then point `SIGNPATH_SIGNING_POLICY_SLUG` at the policy that
uses it, with manual approval (the Foundation requires it for every
release).

Each release then waits in the sign-binaries and sign-installer jobs (up to
about 6 hours each) until the request is approved in SignPath.
