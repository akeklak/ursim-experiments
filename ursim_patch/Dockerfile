FROM universalrobots/ursim_e-series:5.25.2

ARG URCONTROL_PATCH_MODE=current-residual-probe
COPY patch_urcontrol.py /opt/ursim-patch/patch_urcontrol.py

# Preserve the vendor binary in the derived image, write a separate patched
# file, verify it, and only then switch the standard entrypoint's path. The
# named PolyScope/configuration volumes are not touched by this image layer.
RUN cp --preserve=mode /ursim/URControl /ursim/URControl.stock-5.25.2 \
    && python3 /opt/ursim-patch/patch_urcontrol.py \
       --mode "${URCONTROL_PATCH_MODE}" \
       /ursim/URControl.stock-5.25.2 /ursim/URControl.patched \
    && mv /ursim/URControl.patched /ursim/URControl \
    && sha256sum /ursim/URControl.stock-5.25.2 /ursim/URControl

LABEL org.opencontainers.image.title="URSim UR20 current-residual research probe" \
      io.contact-lab.scope="URSim 5.25.2 simulated -r mode only" \
      io.contact-lab.stock-sha256="ff8a793ae5e73113a5f16dd281686107e75568dec2e1c042a85fdde3484cf5a5"
