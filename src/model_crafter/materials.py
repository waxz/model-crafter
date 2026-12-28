"""Materials: density (rho, kg/m³), stiffness and yield (copied from robot-studio's worldstudio/design_check.py)."""

MATERIALS = {
    "aluminium 6061-T6": dict(E=68.9e9, nu=0.33, rho=2700.0, yield_=276e6),
    "aluminium 5052-H32": dict(E=70.3e9, nu=0.33, rho=2680.0, yield_=193e6),
    "aluminium 7075-T6": dict(E=71.7e9, nu=0.33, rho=2810.0, yield_=503e6),
    "aluminium A356-T6 (cast)": dict(E=72.4e9, nu=0.33, rho=2670.0, yield_=165e6),
    "steel S355": dict(E=210e9, nu=0.30, rho=7850.0, yield_=355e6),
    # an estimate for a bought actuator modelled as its outer shape (a vendor's STEP): its mass over that solid's volume. Damiao's
    # DM-J4340P (about 375 g over 128 cm3) and DM-J4310 (about 300 g over 99 cm3) both come to about 2.9-3.0 g/cm3; a datasheet's
    # mass is better (Mass -> Bought parts)
    "actuator, effective (estimate)": dict(E=70e9, nu=0.33, rho=2900.0, yield_=150e6, note="A motor with its gearbox and driver as its outer solid: about 2.9 g/cm3 (Damiao 43xx). For a mass estimate only."),
    "stainless 304": dict(E=193e9, nu=0.29, rho=8000.0, yield_=215e6),
    "titanium Ti-6Al-4V": dict(E=114e9, nu=0.34, rho=4430.0, yield_=880e6),
    "magnesium AZ91D": dict(E=45e9, nu=0.35, rho=1810.0, yield_=160e6),
    "PA12 (printed)": dict(E=1.7e9, nu=0.40, rho=1010.0, yield_=48e6),
    # 3D-printed and fibre materials. A printed part is not isotropic: it is strongest along its layers and weak across them
    # (the layers peel apart). The solver is isotropic, so each is listed twice: the stiffness of the layer plane, and the yield
    # of the direction the load pulls (pick "across layers" when the load pulls layers apart: the safe side). Typical datasheet
    # values of a common filament at 100 % infill; a real print is weaker (infill, nozzle, temperature, moisture): test a coupon.
    "PLA (printed, along layers)": dict(E=3.5e9, nu=0.36, rho=1240.0, yield_=50e6, note="FDM, 100 % infill, loaded along the layers. Brittle, creeps above 50 C."),
    "PLA (printed, across layers)": dict(E=3.0e9, nu=0.36, rho=1240.0, yield_=30e6, note="FDM, the load pulls the layers apart: about 60 % of the strength along them."),
    "PETG (printed, along layers)": dict(E=2.1e9, nu=0.38, rho=1270.0, yield_=45e6, note="FDM, 100 % infill, along the layers. Tougher than PLA, creeps less."),
    "PETG (printed, across layers)": dict(E=1.8e9, nu=0.38, rho=1270.0, yield_=28e6, note="FDM, across the layers."),
    "ABS (printed, along layers)": dict(E=2.2e9, nu=0.35, rho=1050.0, yield_=40e6, note="FDM, 100 % infill, along the layers."),
    "ABS (printed, across layers)": dict(E=1.9e9, nu=0.35, rho=1050.0, yield_=24e6, note="FDM, across the layers."),
    "PA-CF, short carbon fibre (printed, along layers)": dict(E=7.0e9, nu=0.38, rho=1200.0, yield_=70e6, note="Chopped carbon fibre in nylon (PA12-CF, PA6-CF), FDM: the fibres line up along the road, so it is stiff along the layers."),
    "PA-CF, short carbon fibre (printed, across layers)": dict(E=2.5e9, nu=0.38, rho=1200.0, yield_=35e6, note="Chopped carbon fibre in nylon, across the layers: the fibres do not help here, little better than plain nylon."),
    "PLA-CF, short carbon fibre (printed, along layers)": dict(E=5.0e9, nu=0.36, rho=1300.0, yield_=55e6, note="Chopped carbon fibre in PLA: stiffer than PLA, but brittle."),
    "PLA-CF, short carbon fibre (printed, across layers)": dict(E=3.2e9, nu=0.36, rho=1300.0, yield_=28e6, note="Chopped carbon fibre in PLA, across the layers."),
    "CFRP quasi-isotropic laminate": dict(E=50e9, nu=0.30, rho=1550.0, yield_=350e6, note="Carbon-fibre sheet, layers in 0/45/90/-45: about equal in the plane. It does not yield: it breaks, so 350 MPa is a design strength (about half the failure). Not valid across the thickness. A unidirectional layup is not isotropic: do not use this for it."),
}
