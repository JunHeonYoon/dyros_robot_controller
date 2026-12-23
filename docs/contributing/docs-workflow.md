# Documentation Workflow

## Local Preview

Install dependencies:

```bash
python3 -m pip install -r docs/requirements.txt
```

Serve locally:

```bash
mkdocs serve
```

Build strictly before publishing:

```bash
mkdocs build --strict
```

## Writing Rules

- Keep user-facing guides in `docs/`.
- Keep command examples copy-pasteable from the repository root unless the page says otherwise.
- Prefer short task-focused pages over one large reference page.
- Link to source files when a concept depends on implementation details.

## Deployment

The GitHub Actions workflow in `.github/workflows/docs.yml` has two jobs.

| Job | Runs on | Does |
| --- | --- | --- |
| `build` | every pull request, every push to `devel` and `main` | `mkdocs build --strict`; a broken link or a missing page fails the check |
| `deploy` | every push to `main`, and a manual run of the workflow on `main` | `mkdocs gh-deploy`: builds the site and pushes it to the `gh-pages` branch |

GitHub Pages serves the `gh-pages` branch (repository **Settings → Pages → Source: Deploy from a branch, `gh-pages`, `/ (root)`**). The site therefore shows the documentation of `main`: a change in `devel` appears on the site when `devel` is merged into `main`.

To publish again without a new commit, open **Actions → Documentation → Run workflow** and select `main`.
