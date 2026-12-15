"""Entry point of the portable build (PyInstaller): starts the local simulator and opens the browser."""

from rmcsim.server import main

if __name__ == "__main__":
    raise SystemExit(main())
