# References

Sources for the methods used in this repository, standards for orientation, and sources to use when replacing
placeholders. **Verify the bibliographic details (editions, pages, DOIs) before publishing or citing**: entries were
written from general knowledge and have not been checked against the sources. Add a DOI or URL to every entry
when you confirm it.

Legend: **Used** = the code follows the standard formulation of this source. **Verify** = recommended source to
confirm a placeholder or background value, not yet applied. **Scope** = standard listed for orientation only, no
compliance is claimed.

---

## 1. Methods used in the Phase 2 modules

### Kinematics and dynamics (`kinematics.m`, `dynamics.m`)

1. Craig, J. J. *Introduction to Robotics: Mechanics and Control*, 3rd ed. Pearson, 2005. **Used**: homogeneous
   transforms, forward kinematics.
2. Siciliano, B., Sciavicco, L., Villani, L., Oriolo, G. *Robotics: Modelling, Planning and Control*. Springer, 2009.
   **Used**: Jacobian, differential inverse kinematics.
3. Wampler, C. W. Manipulator inverse kinematic solutions based on vector formulations and damped least-squares
   methods. *IEEE Transactions on Systems, Man, and Cybernetics*, 16(1), 93-101, 1986. **Used**: damped least squares.
4. Nakamura, Y., Hanafusa, H. Inverse kinematic solutions with singularity robustness for robot manipulator
   control. *Journal of Dynamic Systems, Measurement, and Control*, 108(3), 163-171, 1986. **Used**: damped least squares.
5. Meriam, J. L., Kraige, L. G. *Engineering Mechanics: Dynamics*. Wiley (multiple editions). **Used**: rigid-body
   inertia, parallel-axis theorem.

### Structural mechanics (`structural.m`)

6. Budynas, R. G., Nisbett, J. K. *Shigley's Mechanical Engineering Design*, 11th ed. McGraw-Hill, 2020.
   **Used**: distortion-energy (von Mises) shaft sizing, column buckling, stress concentration.
7. Beer, F. P., Johnston, E. R., DeWolf, J. T., Mazurek, D. F. *Mechanics of Materials*. McGraw-Hill (multiple
   editions). **Used**: bending, torsion, transverse shear, beam deflection.
8. Young, W. C., Budynas, R. G., Sadegh, A. M. *Roark's Formulas for Stress and Strain*, 8th ed. McGraw-Hill, 2012.
   **Used**: thin-walled tube and cantilever formulas (cross-check).
9. NASA. *Buckling of Thin-Walled Circular Cylinders*, NASA SP-8007, 1965 (revised 1968). **Used**: classical
   shell buckling stress and the knockdown-factor concept (the 0.4 value is a placeholder).

### Materials (`materials.m`)

10. Ashby, M. F. *Materials Selection in Mechanical Design*, 5th ed. Butterworth-Heinemann, 2017. **Used**:
    performance indices sqrt(E)/rho and sigma_y^(2/3)/rho for light beams.

### Thermal analysis (`thermal.m`)

11. Incropera, F. P., DeWitt, D. P., Bergman, T. L., Lavine, A. S. *Fundamentals of Heat and Mass Transfer*, 7th ed.
    Wiley, 2011. **Used**: fin equation, convection, linearised radiation.
12. Moritz, A. R., Henriques, F. C. Studies of thermal injury: II. The relative importance of time and surface
    temperature in the causation of cutaneous burns. *American Journal of Pathology*, 23(5), 695-720, 1947.
    **Verify**: background for the skin and surface temperature limits (the 43 C touch limit is a placeholder).

### Fatigue and reliability (`fatigue.m`)

13. Budynas, R. G., Nisbett, J. K. *Shigley's Mechanical Engineering Design*, 11th ed. McGraw-Hill, 2020 (see 6).
    **Used**: S-N curve construction, Marin factors, reliability factors, Goodman criterion, notch sensitivity.
14. Basquin, O. H. The exponential law of endurance tests. *Proceedings of the ASTM*, 10, 625-630, 1910.
    **Used**: log-log S-N relation.
15. Miner, M. A. Cumulative damage in fatigue. *Journal of Applied Mechanics*, 12(3), A159-A164, 1945.
    **Used**: linear damage accumulation.

### Optimisation (`optimization.m`)

16. Ashby (see 10). **Used**: material choice under constraints.
17. Manufacturer catalogues of brushless motors and planetary or harmonic gearboxes. **Verify**: replace the
    placeholder torque-density models with real parts (no specific product has been used).

### Software

18. MathWorks. MATLAB documentation: `exportgraphics`, `convhulln`, `cumtrapz`, `jsondecode`.
    https://www.mathworks.com/help/matlab/ **Used**: functions called by the code.

---

## 2. Data to verify before relying on the results

### Anthropometry and Phase 1 inputs

19. Gordon, C. C., et al. *2012 Anthropometric Survey of U.S. Army Personnel: Methods and Summary Statistics*.
    Technical Report NATICK/TR-15/007, U.S. Army Natick Soldier Research, Development and Engineering Center, 2014.
    **Verify**: ranges for limb, hand and finger dimensions entered as `user_supplied` in Phase 1.
20. Phase 1 literature-backed parameters: copy their citations from `phase1_report.md` into this file
    (section 4) when each Phase 1 export is committed.

### Material properties (candidates in `config.m`: Al 6061-T6, Al 7075-T6, Ti-6Al-4V, PA12)

21. *MMPDS Handbook* (Metallic Materials Properties Development and Standardization). **Verify**: aluminium and
    titanium strength, fatigue and modulus values.
22. *ASM Handbook, Volume 2: Properties and Selection: Nonferrous Alloys and Special-Purpose Materials*. ASM
    International, 1990. **Verify**: aluminium and titanium properties.
23. Supplier datasheets for the PA12 grade and the printing process (MJF or SLS), and coupon tests in the build
    direction used. **Verify**: modulus, strength, anisotropy, fatigue (currently an estimate).
24. ISO/ASTM 52900:2021, *Additive manufacturing: General principles: Fundamentals and vocabulary*. **Scope**.

### Prosthetic design requirements

25. Biddiss, E. A., Chau, T. T. Upper limb prosthesis use and abandonment: A survey of the last 25 years.
    *Prosthetics and Orthotics International*, 31(3), 236-257, 2007. **Verify**: weight and usability as reasons
    for rejection (context for the mass budget).
26. Belter, J. T., Segil, J. L., Dollar, A. M., Weir, R. F. Mechanical design and performance specifications of
    anthropomorphic prosthetic hands: A review. *Journal of Rehabilitation Research and Development*, 50(5),
    599-618, 2013. **Verify**: grip force, speed and mass targets for the hand.
27. Mak, A. F. T., Zhang, M., Boone, D. A. State-of-the-art research in lower-limb prosthetic biomechanics-socket
    interface: A review. *Journal of Rehabilitation Research and Development*, 38(2), 161-174, 2001.
    **Verify**: soft-tissue pressure tolerance (lower limb: check applicability to the forearm).

---

## 3. Standards for orientation (no compliance claimed)

28. ISO 14971:2019, *Medical devices: Application of risk management to medical devices*. **Scope**.
29. ISO 10993-1, *Biological evaluation of medical devices: Part 1: Evaluation and testing within a risk
    management process*. **Scope**: skin-contact materials.
30. IEC 60601-1, *Medical electrical equipment: Part 1: General requirements for basic safety and essential
    performance*. **Scope**: electrical safety.
31. IEC 62133-2, *Secondary cells and batteries containing alkaline or other non-acid electrolytes: Safety
    requirements for portable sealed secondary lithium cells and batteries*. **Scope**: battery.
32. ISO 22523:2006, *External limb prostheses and external orthoses: Requirements and test methods*. **Scope**.
33. ISO 10328:2016, *Prosthetics: Structural testing of lower-limb prostheses: Requirements and test methods*.
    **Scope**: lower limb only; mentioned as an example of structural test practice.
34. ISO 13732-1:2006, *Ergonomics of the thermal environment: Methods for the assessment of human responses to
    contact with surfaces: Part 1: Hot surfaces*. **Scope**: external surface temperature limits.
35. IEC 62304, *Medical device software: Software life cycle processes*. **Scope**: if the control software is
    ever developed for a device.

---

## 4. Module to reference map

| Module | References |
|--------|------------|
| `kinematics.m` | 1, 2, 3, 4 |
| `dynamics.m` | 5, 6 |
| `structural.m` | 6, 7, 8, 9 |
| `materials.m` | 10, 21, 22, 23 |
| `thermal.m` | 11, 12, 34 |
| `fatigue.m` | 6, 13, 14, 15 |
| `optimization.m` | 10, 17, 25, 26 |
| Phase 1 inputs | 19, 20, 27 |
| Safety and regulation | 28 to 35 |