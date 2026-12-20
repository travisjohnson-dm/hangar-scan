# Hosted web app

One [Modal](https://modal.com) app serves the viewer and the upload API, and starts a
8-core machine for each scan. Results go to a private
[Cloudflare R2](https://developers.cloudflare.com/r2/) bucket, and downloads use signed links
that last 6 hours (a new one is made on every click). Scans keep going if the browser is closed,
and each one can be reopened from its address.

    modal_app.py   the two Modal functions: web server and scan
    web.py         the API, the same one runner/serve.py offers locally
    worker.py      one scan: fetch the STL, run `runner.run`, store the results
    store.py       the bucket

Nothing here changes the simulation: the hosted app runs the same command as `make run`.

## Setting it up

1. In Cloudflare, turn on R2, create a bucket, and create an API token with Object Read & Write
   on that bucket only.
2. Create a Modal account and log in: `uv run --group deploy modal setup`.
3. Store the bucket's details as a Modal secret called `hangar-scan-r2`, on Modal's Secrets page,
   with the keys `R2_ACCOUNT_ID`, `R2_BUCKET`, `R2_ACCESS_KEY_ID` and `R2_SECRET_ACCESS_KEY`.
   They never go in this repository.
4. `make deploy`, which prints the public address.

## Limits

Anyone with the link can start a scan, so `web.py` stops at 15 a day (UTC) and Modal runs at most 4 at
once. One upload gets 110 minutes of scanning, with no retry, and a restarted machine doesn't get
more. At Modal's listed rates that puts the worst day at about USD 15. Set a spending limit in Modal as well. Uploads stop at 300 MB, and everyone with the link
can see every finished scan.
