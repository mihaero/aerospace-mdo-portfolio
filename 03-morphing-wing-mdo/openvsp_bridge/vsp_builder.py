
import os
import tempfile
from pathlib import Path

import numpy as np
import openvsp as vsp


class VSPMorphingWingBuilder:
    """
    Builds a spanwise morphing wing using OpenVSP 3.56.0.

    Geometry:
        - Configurable span
        - Configurable root and tip chords
        - Custom airfoil sections
        - Spanwise smoothstep trailing-edge deflection
    """

    def __init__(
        self,
        span: float = 2000.0,
        root_chord: float = 300.0,
        tip_chord: float = 150.0
    ):

        self.span = float(span)
        self.root_chord = float(root_chord)
        self.tip_chord = float(tip_chord)

        if self.span <= 0:
            raise ValueError("Span must be positive.")

        if self.root_chord <= 0 or self.tip_chord <= 0:
            raise ValueError("Chord lengths must be positive.")

        # Initialize OpenVSP model
        vsp.VSPRenew()
        vsp.ClearVSPModel()

        # Create wing
        self.wing_id = vsp.AddGeom("WING")
        vsp.SetGeomName(self.wing_id, "MorphingUAVWing")

        vsp.Update()

        # Retrieve wing cross-section surface
        self.xsec_surf_id = vsp.GetXSecSurf(
            self.wing_id, 0
        )

        # Default OpenVSP wing should have root and tip sections.
        initial_count = vsp.GetNumXSec(self.xsec_surf_id)

        if initial_count != 2:
            raise RuntimeError(
                f"Expected 2 initial wing sections, got {initial_count}."
            )

        print("OpenVSP wing initialized successfully.")

    def _set_section_parameters(self, stations):
        """
        Creates intermediate wing sections and defines
        the span and chord dimensions of each segment.
        """

        # Insert intermediate sections.
        # InsertXSec inserts AFTER the specified index.
        interior_count = len(stations) - 2

        for i in range(interior_count):
            vsp.InsertXSec(
                self.wing_id,
                1,
                vsp.XS_FILE_AIRFOIL
            )
            vsp.Update()

            print(
                "Sections after insertion:",
                vsp.GetNumXSec(self.xsec_surf_id)
            )

        vsp.Update()

        section_count = vsp.GetNumXSec(
            self.xsec_surf_id
        )

        if section_count != len(stations):
            raise RuntimeError(
                f"Expected {len(stations)} sections, "
                f"but OpenVSP created {section_count}."
            )

        # Linear chord distribution between root and tip.
        chords = (
            self.root_chord
            + stations * (self.tip_chord - self.root_chord)
        )

        # Each XSec_i group describes one wing segment.
        for i in range(len(stations) - 1):

            group = f"XSec_{i + 1}"

            segment_span = (
                stations[i + 1] - stations[i]
            ) * self.span

            # Define the three section drivers.
            vsp.SetDriverGroup(
                self.wing_id,
                i + 1,
                vsp.SPAN_WSECT_DRIVER,
                vsp.ROOTC_WSECT_DRIVER,
                vsp.TIPC_WSECT_DRIVER
            )

            # Set actual segment dimensions.
            vsp.SetParmVal(
                self.wing_id,
                "Span",
                group,
                float(segment_span)
            )

            vsp.SetParmVal(
                self.wing_id,
                "Root_Chord",
                group,
                float(chords[i])
            )

            vsp.SetParmVal(
                self.wing_id,
                "Tip_Chord",
                group,
                float(chords[i + 1])
            )

        vsp.Update()

        print(
            f"Created {section_count} wing sections "
            f"across {self.span:.2f} mm."
        )

    def apply_spanwise_smoothstep_airfoils(
        self,
        span_stations: np.ndarray,
        deflection_profile: np.ndarray,
        base_airfoil_coords: np.ndarray
    ):
        """
        Applies custom airfoil coordinates to each wing section.

        span_stations:
            Normalized spanwise locations from 0 to 1.

        deflection_profile:
            Trailing-edge deflections in radians.

        base_airfoil_coords:
            Nx2 array containing Selig-style airfoil coordinates.
        """

        stations = np.asarray(
            span_stations, dtype=float
        )

        deflections = np.asarray(
            deflection_profile, dtype=float
        )

        coords = np.asarray(
            base_airfoil_coords, dtype=float
        )

        # Input validation
        if stations.ndim != 1:
            raise ValueError("Span stations must be one-dimensional.")

        if deflections.ndim != 1:
            raise ValueError("Deflections must be one-dimensional.")

        if len(stations) != len(deflections):
            raise ValueError(
                "Stations and deflections must have equal lengths."
            )

        if len(stations) < 2:
            raise ValueError("At least two stations are required.")

        if not np.isclose(stations[0], 0.0):
            raise ValueError("First station must be 0.0.")

        if not np.isclose(stations[-1], 1.0):
            raise ValueError("Last station must be 1.0.")

        if np.any(np.diff(stations) <= 0):
            raise ValueError(
                "Span stations must be strictly increasing."
            )

        if coords.ndim != 2 or coords.shape[1] != 2:
            raise ValueError(
                "Airfoil coordinates must have shape (N, 2)."
            )

        if len(coords) < 10 or not np.all(np.isfinite(coords)):
            raise ValueError("Invalid airfoil coordinate array.")

        if not np.all(np.isfinite(deflections)):
            raise ValueError("Deflections must be finite.")

        if np.any((stations < 0) | (stations > 1)):
            raise ValueError(
                "Normalized stations must lie between 0 and 1."
            )

        # 1. Build wing planform
        self._set_section_parameters(stations)

        # 2. Convert every section to file-based airfoil.
        for i in range(len(stations)):

            vsp.ChangeXSecShape(
                self.xsec_surf_id,
                i,
                vsp.XS_FILE_AIRFOIL
            )

        vsp.Update()

        # 3. Apply individual airfoil coordinates.
        for i, delta in enumerate(deflections):

            xsec_id = vsp.GetXSec(
                self.xsec_surf_id,
                i
            )

            # Compute smoothstep-deflected airfoil.
            x_deflected, y_deflected = (
                self._compute_smoothstep_airfoil(
                    coords,
                    float(delta)
                )
            )

            deflected_coords = np.column_stack(
                (x_deflected, y_deflected)
            )

            # Write temporary Selig-style DAT file.
            temp_path = None

            try:
                with tempfile.NamedTemporaryFile(
                    mode="w",
                    suffix=".dat",
                    prefix=f"morph_airfoil_{i}_",
                    delete=False
                ) as temp_file:

                    temp_path = Path(temp_file.name)

                    temp_file.write(
                        f"MorphingAirfoil_Section_{i}\n"
                    )

                    np.savetxt(
                        temp_file,
                        deflected_coords,
                        fmt="%.8f"
                    )

                # Import coordinates into OpenVSP.
                vsp.ReadFileAirfoil(
                    xsec_id,
                    str(temp_path)
                )

            finally:
                if temp_path is not None and temp_path.exists():
                    temp_path.unlink()

            print(
                f"Section {i}: "
                f"eta = {stations[i]:.3f}, "
                f"deflection = {np.degrees(delta):.2f} deg"
            )

        # 4. Final geometry update.
        vsp.Update()

        print(
            "\nSuccessfully mapped "
            f"{len(stations)} morphing airfoil sections!"
        )

        return self.wing_id

    @staticmethod
    def _compute_smoothstep_airfoil(
        coords: np.ndarray,
        delta: float,
        hinge_x: float = 0.7
    ):
        """
        Applies smoothstep trailing-edge deformation.

        The displacement is zero at the hinge and
        increases smoothly toward the trailing edge.

        delta is expressed in radians.
        """

        x = coords[:, 0]
        y = coords[:, 1]

        x_deflected = x.copy()
        y_deflected = y.copy()

        # Points aft of the morphing hinge.
        mask = x >= hinge_x

        if np.any(mask):

            xi = (
                (x[mask] - hinge_x)
                / (1.0 - hinge_x)
            )

            # Cubic smoothstep function.
            smooth_blend = (
                3.0 * xi**2
                - 2.0 * xi**3
            )

            # Smooth trailing-edge displacement.
            displacement = (
                (x[mask] - hinge_x)
                * np.tan(delta)
                * smooth_blend
            )

            y_deflected[mask] = (
                y[mask] - displacement
            )

        return x_deflected, y_deflected
