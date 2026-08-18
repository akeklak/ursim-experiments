FROM python:3.12-slim

ENV PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    MUJOCO_GL=disable

RUN apt-get update \
    && apt-get install -y --no-install-recommends \
      build-essential \
      cmake \
      git \
      libboost-program-options-dev \
      libboost-system-dev \
      libboost-thread-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/contact-lab
COPY requirements.txt .
RUN pip install --no-cache-dir -r requirements.txt

# Generate the official UR20 URDF once while building. robot_descriptions pins
# Universal Robots' description repository and xacrodoc resolves its Xacro.
RUN pip install --no-cache-dir xacrodoc \
    && python -c "from robot_descriptions import ur20_description as d; from robot_descriptions._xacro import get_urdf_path; print(get_urdf_path(d))"

COPY app ./app
EXPOSE 8000

CMD ["uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8000"]
