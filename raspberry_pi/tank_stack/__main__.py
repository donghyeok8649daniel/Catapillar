import os

# Application launch only: keep tiny filter matrices from spawning BLAS teams.
# Embedding/importing the library does not change the caller's environment.
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")

if __name__ == "__main__":
    from .app import main
    raise SystemExit(main())
