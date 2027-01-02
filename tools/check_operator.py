"""Exercise the README on the built-in simulation in a new browser.

Run from the project root with Playwright and Chromium installed.
No hardware backend, persisted browser profile or external URL is accepted.
"""

import os
import re
import subprocess
import time

from playwright.sync_api import Error, expect, sync_playwright

with sync_playwright() as playwright:
    browser = playwright.chromium.launch(executable_path=os.getenv("CHROMIUM"))
    page = browser.new_page()
    page.set_default_timeout(25000)
    errors = []
    page.on("pageerror", lambda e: errors.append(str(e)))
    url = "http://localhost:8080"
    process = subprocess.Popen(["./build/pendulum_rig"])
    try:
        for _ in range(100):
            if process.poll() is not None:
                raise RuntimeError("Simulator failed to start")
            try:
                response = page.request.get(url + "/api/info", timeout=2000)
            except Error:
                time.sleep(0.1)
            else:
                break
        else:
            raise RuntimeError("No local simulator")
        assert process.poll() is None and response.json()["real"] is False
        page.goto(url, wait_until="domcontentloaded")
        expect(page.locator("#rig")).to_have_text("Simulation", timeout=25000)
        action = page.locator("#action")
        expect(action).to_have_text("Start motors", timeout=25000)
        state = page.locator("#state")
        expect(state).to_have_text("Ready", timeout=25000)
        print("Ready", flush=True)
        action.click()
        expect(state).to_have_text("Running", timeout=15000)
        page.locator('[data-pose="up"]').click()
        expect(page.locator("#upper-angle")).to_have_text(
            re.compile(r"^-?1[6-8][0-9]"), timeout=20000
        )
        print("Running", page.locator("#upper-angle").inner_text(), flush=True)
        page.locator('[data-act="cut_can"]').click()
        expect(state).to_have_text("Stopped", timeout=15000)
        print("Stopped", page.locator("#reasons").inner_text(), flush=True)
        assert page.request.post(url + "/api/move", data={}).status == 403
        for payload in (
            {"link": 2**32, "value": 0},
            {"link": 1, "spin": 2, "value": 0},
        ):
            assert (
                page.request.post(
                    url + "/api/move", data=payload, headers={"X-Pendulum": "operator"}
                ).status
                == 400
            )
        assert not errors, errors
    finally:
        if process.poll() is None:
            process.terminate()
        process.wait(timeout=15)
        browser.close()
