"""Smoke-test File > Open in the VisualCircuit editor."""

import os

from selenium import webdriver
from selenium.webdriver.common.by import By
from selenium.webdriver.support import expected_conditions as EC
from selenium.webdriver.support.ui import WebDriverWait


def test_open_project(driver):
    driver.get(os.getenv("VISUALCIRCUIT_URL", "http://localhost:4000"))
    wait = WebDriverWait(driver, 20)
    file_menu = wait.until(
        EC.element_to_be_clickable((By.XPATH, "//button[normalize-space()='File']"))
    )
    # Observe the file input click without opening a native file chooser.
    project_input = driver.find_element(By.ID, "openProjectInput")
    driver.execute_script(
        """
        arguments[0].addEventListener('click', event => {
            event.preventDefault();
            event.target.dataset.opened = 'true';
        }, {once: true});
        """,
        project_input,
    )
    file_menu.click()
    wait.until(
        EC.element_to_be_clickable(
            (By.XPATH, "//*[@role='menuitem' and normalize-space()='Open']")
        )
    ).click()
    assert project_input.get_attribute("data-opened") == "true", (
        "File > Open did not activate the project file input"
    )


if __name__ == "__main__":
    options = webdriver.ChromeOptions()
    options.add_argument("--headless=new")
    options.add_argument("--window-size=1440,900")
    hub = os.getenv("SELENIUM_REMOTE_URL")
    if hub:
        browser = webdriver.Remote(command_executor=hub, options=options)
    else:
        browser = webdriver.Chrome(options=options)
    with browser:
        test_open_project(browser)
