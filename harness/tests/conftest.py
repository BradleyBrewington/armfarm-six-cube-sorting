def pytest_configure(config):
    # The ignored artifact root does not exist in a fresh checkout. Pytest creates
    # its basetemp directory, but does not create that directory's parents.
    (config.rootpath / "artifacts").mkdir(exist_ok=True)
