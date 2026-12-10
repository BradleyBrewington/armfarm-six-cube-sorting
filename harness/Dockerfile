FROM python:3.11-slim-bookworm@sha256:ef56ae98435cc40d8a27020b0b32a9941515acd5840f0fba34858bb34dd362d1
LABEL org.opencontainers.image.source="https://github.com/Earthship-Corporation/ArmFarm-Bench"
ARG UV_VERSION=0.13.12
RUN apt-get update && apt-get install -y --no-install-recommends openssh-client \
    && rm -rf /var/lib/apt/lists/* \
    && pip install --no-cache-dir uv==${UV_VERSION} \
    && groupadd --gid 10001 bench && useradd --uid 10001 --gid bench --create-home bench
WORKDIR /app
COPY pyproject.toml uv.lock /app/
RUN uv sync --locked --no-dev --no-install-project --no-cache
COPY src /app/src
RUN uv sync --locked --no-dev --no-editable --no-cache \
    && mkdir /data && chown bench:bench /data
ENV PATH="/app/.venv/bin:$PATH" PYTHONDONTWRITEBYTECODE=1 PYTHONUNBUFFERED=1 \
    HOME=/tmp/bench XDG_CACHE_HOME=/tmp/cache
USER bench
ENTRYPOINT ["armfarm-bench"]
CMD ["--help"]
