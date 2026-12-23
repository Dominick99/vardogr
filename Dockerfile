FROM python:3.11-slim

WORKDIR /app

# Install Python dependencies first so Docker caches this layer
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

COPY src/ ./src/

CMD ["python", "-m", "src.run_sim"]
