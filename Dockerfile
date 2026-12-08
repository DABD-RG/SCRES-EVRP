FROM python:3.11-slim

WORKDIR /app

# Install system dependencies required by geographic libraries (osmnx/shapely/geopandas)
RUN apt-get update && apt-get install -y \
    libspatialindex-dev \
    gcc \
    g++ \
    && rm -rf /var/lib/apt/lists/*

# Copy requirements and install
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

# Copy application code
COPY . .

# Hugging Face Spaces expose port 7860 by default
EXPOSE 7860

# Start the FastAPI application
CMD ["uvicorn", "main:app", "--host", "0.0.0.0", "--port", "7860"]
