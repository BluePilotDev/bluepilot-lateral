"""The steering modules' own numbers that the table rows (core/strategy.py) and the panda's gain curves
(core/limits.py, safety/ford_gain_curves.h) take from a module's files. Generated: do not edit by hand.

The project's generator writes this file from its measurements of each module; its check regenerates it and fails
on any difference. Every table names the (strategy F188, data file F10A) pairs it was measured on, which agree number
for number, and a checksum of each pair's source. Numbers are the shortest decimals equal to the module's float32
(or its fixed-point value as float32).
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Source:
  strategy: str   # F188
  data_file: str  # F10A
  sha256: str     # a checksum of the source the numbers were measured on


@dataclass(frozen=True)
class ModulePreview:
  """How the module previews the path it is sent (core/strategy.py Preview)."""
  sources: tuple[Source, ...]
  t_max: float                      # s, the preview time T on a straight
  t_min: float                      # s, its floor
  t_per_curvature: float            # s per 1/m: how much the curvature followed shortens T
  t_precision: float                # s: how much the precision bit shortens T
  t_rise: float                     # s/s: how fast T recovers
  t_fall: float                     # s/s: how fast T falls (negative)
  speeds_kph: tuple[float, ...]     # the speed axis of the two distance clamps
  d_low: tuple[float, ...]          # m: the lower clamp on the preview distance
  d_high: tuple[float, ...]         # m: the upper clamp
  k2_distances: tuple[float, ...]   # m: the K2 table's distance axis
  k2: tuple[float, ...]             # 1/m per rad, read straight between the points
  curvature_rate: float             # 1/m per s: how fast the module moves its copy of the curvature signal
  path_angle_rate: float            # rad/s: the same for the path angle signal


@dataclass(frozen=True)
class ModuleLimit:
  """The module's lateral acceleration limit in mode 1, the mode BluePilot requests."""
  sources: tuple[Source, ...]
  speeds_kph: tuple[float, ...]     # the module's own speed axis
  lat_accel: tuple[float, ...]      # m/s^2


@dataclass(frozen=True)
class ModuleRow:
  """One row of the table (core/strategy.py builds STRATEGY_TABLE from ROWS): the exact pairs it is for, its
  module's numbers, and what they rest on. path_angle is the one switch: on only where the row's whole lateral step
  was checked against a model of the module (path_angle_run names the result), with its preview and the T it starts at."""
  vehicle: str                       # what the row was read from, for people
  pairs: tuple[tuple[str, str], ...] # (F188, F10A); '*': any data file (only with a named loan)
  level: str                         # 'full', 'curvature', 'fallback' or 'not_supported'
  note: str                          # a short label for the source the row comes from
  preview: ModulePreview | None
  limit: ModuleLimit | None
  t_start: float | None              # s: the module's T when it starts; None: its start-up was not run
  evidence: str                      # 'executed', 'read' or 'unread'
  basis: str                         # what ran, or was read
  path_angle: bool
  path_angle_run: str                # the model result that turned path angle on; '' when off
  panda_curve: int                   # the panda's gain curve (1-based, PANDA_CURVES); 0: none
  ramp_type: int                     # LatCtlRampType_D_Rq while steering and in the frames that end a request
  lent: str                          # a project choice lending this row another pair's numbers; '' when none
  panda_limit: int = 0               # the panda's CAN FD lateral acceleration table (1-based, PANDA_LIMITS); 0: comma's cap
  panda_bound: int = 0               # the number car init sends the panda (1-based, PANDA_BOUNDS); 0: none
  at_once: bool = False              # the first frame after an inactive one taken whole (executed): quick engage


# F-150 2021-23 and Lightning
PREVIEW_F150_2021 = ModulePreview(
  sources=(
    Source('ML3V-14D003-BD', 'ML34-14D007-EDL', '3cc28ac2cc31f34d559846b9996e6aa0fc33beba4e779ef4667f0f7ad76fe1c5'),
    Source('ML3V-14D003-BD', 'ML34-14D007-BDL', 'bc57dd18f2086610b8bf60ac36b7cf386b839f2625eca55101322ccbc4a9fbab'),
    Source('ML3V-14D003-BD', 'ML34-14D007-EAL', '99f34157b13117ac11f2a3de3c010b35013bb78f8fd8d8f9d0beb69edbd29f8e'),
    Source('RL38-14D003-AA', 'RL38-14D007-DD', '65fc3b1e0ef9e614239fd0170152a751362e25f75e07cfd5902d76508afa975d'),
    Source('RL38-14D003-AA', 'RL38-14D007-AD', '1e71c0dbe9ce8ae8e1cf354518d78fd4ba960f5872ea51bac5ea6f8de23eca60'),
  ),
  t_max=2.0,
  t_min=1.35,
  t_per_curvature=1200.0,
  t_precision=0.2,
  t_rise=0.15,
  t_fall=-10.0,
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  d_low=(15.0, 15.0, 25.0, 41.666664, 50.0, 46.944443, 57.77778, 79.44444),
  d_high=(15.0, 15.0, 25.0, 41.666664, 55.555557, 72.22222, 88.888885, 122.22222),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.196, 0.098, 0.0653, 0.049, 0.0392, 0.0327, 0.028, 0.0245, 0.0196, 0.0131),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# Explorer 2020-24
PREVIEW_EXPLORER_2020 = ModulePreview(
  sources=(
    Source('M1MC-14D003-AC', 'MB5C-14D007-BD', 'c7ef593c414255a3fbaf496ae72bf1c9e722137e066c57afefe9a0b7265a23ad'),
    Source('L1MC-14D003-AL', 'MB5C-14D007-BA', '57b379e483f2896d3e78ff377063fffa63db290af2beaeea5f9d8a9fa49ca9c4'),
    Source('P1MC-14D003-AA', 'PB5C-14D007-NB', 'a8e60e599ef6c72b2f5df540b1216260784b28c132e0096b75a7e54c09be9c2e'),
    Source('L1MC-14D003-AL', 'LB5C-14D007-BM', 'c63ba3e954082f7b2fda03d1d6cd4bddb3ec5361247f8eb35f8842befaa31e58'),
  ),
  t_max=5.0,
  t_min=3.0,
  t_per_curvature=40.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0),
  d_low=(85.0, 85.0, 85.0, 85.0, 85.0, 85.0, 85.0, 85.0),
  d_high=(140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# Aviator 2020-24
PREVIEW_AVIATOR_2020 = ModulePreview(
  sources=(
    Source('M1MC-14D003-AC', 'MC5C-14D007-AD', '90f19747b12933455617b0713a2108758f40bbef320771b05d5d7c5880633d5d'),
    Source('M1MC-14D003-AC', 'MC5C-14D007-CC', 'e53a7388612082cacd54229839ce2e3f2aa467cf41f474268553b009627d606e'),
    Source('M1MC-14D003-AC', 'MC5C-14D007-CD', 'e53a7388612082cacd54229839ce2e3f2aa467cf41f474268553b009627d606e'),
    Source('M1MC-14D003-AC', 'MC5C-14D007-DD', 'a1d7cbf4520c5eb848103593dc80f346b8a84605e6093172e9227a0cad5e23e4'),
    Source('P1MC-14D003-AA', 'PC5C-14D007-AB', '4e2c26480c28dd1648a07b9c87af552d64259be790770f8fb5dfda9006ee2718'),
    Source('P1MC-14D003-AA', 'PC5C-14D007-CB', '9494d8973376b663994458facf417d3fb2d63fb6507ae7acd000e9469c103649'),
  ),
  t_max=5.0,
  t_min=3.0,
  t_per_curvature=20.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0),
  d_low=(85.0, 85.0, 85.0, 85.0, 85.0, 85.0, 85.0, 85.0),
  d_high=(140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0, 140.0),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# Ranger 2024-25
PREVIEW_RANGER = ModulePreview(
  sources=(
    Source('RB3C-14D003-AA', 'RB3C-14D007-ECC', 'd03fcf939074f3ce1bd49541d7a2e9412c217fe9f2e38277618452da1ca5229c'),
    Source('RB3C-14D003-AA', 'RB3C-14D007-EEC', '8f49c72374d5612015404235f70fc0e4d899398dba19ebb01ea826c6fd38fde3'),
  ),
  t_max=5.0,
  t_min=3.0,
  t_per_curvature=900.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0),
  d_low=(25.0, 30.0, 40.0, 70.0, 82.5, 87.5, 90.0, 95.0),
  d_high=(40.0, 45.0, 55.0, 95.0, 118.0, 128.0, 140.0, 150.0),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# Maverick 2022-24
PREVIEW_MAVERICK_2022 = ModulePreview(
  sources=(
    Source('NZ6C-14D003-AL', 'NZ6C-14D007-ABD', '1697d092d4a6da7bd261bd8295389b0d0dc590896c2b1f7784cb9bf7929d019b'),
  ),
  t_max=5.0,
  t_min=3.5,
  t_per_curvature=1200.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0),
  d_low=(30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0),
  d_high=(150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0267),
  curvature_rate=0.01,
  path_angle_rate=0.1,
)


# Corsair, Escape and Bronco Sport 2020-22
PREVIEW_LX6C = ModulePreview(
  sources=(
    Source('LX6C-14D003-AL', 'LX6C-14D007-CAH', 'd79b8c8046a5d67ae734a065b098f629f9530636566a6eca4c6e30adfc4a3553'),
  ),
  t_max=5.0,
  t_min=3.5,
  t_per_curvature=1850.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0),
  d_low=(30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0, 30.0),
  d_high=(150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# F-150 2021-23, level BA
PREVIEW_F150_2021_BA = ModulePreview(
  sources=(
    Source('ML3V-14D003-BA', 'ML34-14D007-BDE', 'ab4c3ce587a94e699d1eb17df572aff966a8c3d00f290f29d92b201fd13c8d3a'),
  ),
  t_max=5.0,
  t_min=3.0,
  t_per_curvature=850.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0),
  d_low=(45.0, 45.0, 45.0, 49.85, 80.1515, 93.1481, 95.0, 95.0),
  d_high=(130.0, 130.0, 130.0, 130.0, 130.0, 130.0, 154.074, 172.5926),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# Mustang 2024
PREVIEW_MUSTANG_2024 = ModulePreview(
  sources=(
    Source('PR3C-14D003-AD', 'PR3C-14D007-BF', 'ab6d1239389cae8bbecbdef1f275cd958247638c4b7f7a0ad6c5b5df8b23d5eb'),
    Source('PR3C-14D003-AD', 'PR3C-14D007-EF', '4fa87449589a5a7bf299ad716d13ec4e056a9c09930f5c4a63385cbacd60d0fe'),
  ),
  t_max=5.0,
  t_min=3.0,
  t_per_curvature=1750.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0),
  d_low=(17.5, 17.5, 25.0, 50.0, 83.333336, 108.333336, 133.33333, 166.66667),
  d_high=(5.0, 40.0, 40.0, 40.0, 83.333336, 138.88889, 180.55556, 222.22223),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# Mustang Mach-E 2021-22
PREVIEW_MACHE_2021 = ModulePreview(
  sources=(
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-ANA', '8a146a429e0779b9d1edd91127d37c037f03c6a5e33d356fb9bf4a207b6e55da'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-AMA', 'abe5d97cb356e99ed38c54403fc3cc589164209e6e6080d5ddd9e7f869afb03f'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-ARA', '3c259d8e9988391c18ecda40bdff26043433dea9e3cd4736ab99ee479a56719a'),
    Source('LJ9C-14D003-HA', 'LJ9C-14D007-KNB', '44bbe51602f7bd647e14bc31abb7404736b360d7c0152d9a76ea2680dea1d6f6'),
  ),
  t_max=5.0,
  t_min=3.5,
  t_per_curvature=250.0,
  t_precision=0.0,
  t_rise=0.2,
  t_fall=-2.0,
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  d_low=(30.0, 30.0, 30.0, 30.0, 60.0, 60.0, 60.0, 60.0),
  d_high=(150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0, 150.0),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.4, 0.2, 0.1333, 0.1, 0.08, 0.0667, 0.0571, 0.05, 0.04, 0.0266),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# F-150 2024-26
PREVIEW_F150_2024 = ModulePreview(
  sources=(
    Source('RL14-14D003-AC', 'SL34-14D007-ECD', 'af777e584c02afb9fd7bb13288dc6e5410c60473d35b6daa21f031b3c9716e1a'),
    Source('RL14-14D003-AC', 'SL34-14D007-BCD', '1b12d1ee3f26a941b513248fc3605e6a8d05be145f6a99930435f15cc1489e3a'),
    Source('RL14-14D003-AC', 'SL34-14D007-CCD', '1baf2c4a0c1db45ec4363239caf7fe5337bd85b2b5e32e7648fe0bdb1944751d'),
    Source('RL14-14D003-AC', 'SL34-14D007-EBD', '49d21af5c6f37a83d4d139cdd6df3bf787ce618bc8110ad1f46b1b4fb8d6da37'),
    Source('RL14-14D003-AC', 'SL34-14D007-BAD', '2bce503e5187707d65e2476fa79d00fcdbe856e9a95f8c2c8258c170b0beb267'),
    Source('RL14-14D003-AC', 'SL34-14D007-EFD', 'e3fa00384b8fc958586199364f81c135d38c10568e5aecab2fe140bd2c067f3a'),
    Source('RL14-14D003-AC', 'SL34-14D007-EAD', 'd4d0c531cc6f2f354f432d21436501c41e7075f6950fd1172c2cec7dcabc621f'),
    Source('RL14-14D003-AC', 'SL34-14D007-EED', '33393ff455d4ad97631170192c4b724ef2bd4b914fe2a95e024e9ce7cadf609d'),
    Source('RL14-14D003-AC', 'TL34-14D007-BCA', '9977f9b3a8ca9688a10daf1d8e646d38c9ccfdf6a63e6ebe5f43d796ac2ebfca'),
    Source('RL14-14D003-AC', 'TL34-14D007-BDA', '327a7de2ef06b7e62950e73bba7b51d87c2e23fcc51574d88770021d5e589be8'),
  ),
  t_max=2.1,
  t_min=1.35,
  t_per_curvature=1200.0,
  t_precision=0.0,
  t_rise=0.15,
  t_fall=-10.0,
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  d_low=(25.0, 18.0, 16.666666, 33.333332, 50.0, 46.944443, 57.77778, 79.44444),
  d_high=(25.0, 28.0, 30.0, 48.0, 83.333336, 108.333336, 133.33333, 183.33333),
  k2_distances=(10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0, 80.0, 100.0, 150.0),
  k2=(0.20383999, 0.101919994, 0.067912, 0.050959997, 0.040767998, 0.034007996, 0.029120002, 0.025479998, 0.020383999, 0.013623999),
  curvature_rate=0.003,
  path_angle_rate=0.1,
)


# F-150 2021-23
LIMIT_F150_2021 = ModuleLimit(
  sources=(
    Source('ML3V-14D003-BD', 'ML34-14D007-EDL', '3cc28ac2cc31f34d559846b9996e6aa0fc33beba4e779ef4667f0f7ad76fe1c5'),
    Source('ML3V-14D003-BD', 'ML34-14D007-BDL', 'bc57dd18f2086610b8bf60ac36b7cf386b839f2625eca55101322ccbc4a9fbab'),
    Source('ML3V-14D003-BD', 'ML34-14D007-EAL', '99f34157b13117ac11f2a3de3c010b35013bb78f8fd8d8f9d0beb69edbd29f8e'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099853516),
)


# F-150 Lightning
LIMIT_LIGHTNING = ModuleLimit(
  sources=(
    Source('RL38-14D003-AA', 'RL38-14D007-DD', '65fc3b1e0ef9e614239fd0170152a751362e25f75e07cfd5902d76508afa975d'),
    Source('RL38-14D003-AA', 'RL38-14D007-AD', '1e71c0dbe9ce8ae8e1cf354518d78fd4ba960f5872ea51bac5ea6f8de23eca60'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099853516),
)


# F-150 2024-26
LIMIT_F150_2024 = ModuleLimit(
  sources=(
    Source('RL14-14D003-AC', 'SL34-14D007-ECD', 'af777e584c02afb9fd7bb13288dc6e5410c60473d35b6daa21f031b3c9716e1a'),
    Source('RL14-14D003-AC', 'SL34-14D007-BCD', '1b12d1ee3f26a941b513248fc3605e6a8d05be145f6a99930435f15cc1489e3a'),
    Source('RL14-14D003-AC', 'SL34-14D007-CCD', '1baf2c4a0c1db45ec4363239caf7fe5337bd85b2b5e32e7648fe0bdb1944751d'),
    Source('RL14-14D003-AC', 'SL34-14D007-EBD', '49d21af5c6f37a83d4d139cdd6df3bf787ce618bc8110ad1f46b1b4fb8d6da37'),
    Source('RL14-14D003-AC', 'SL34-14D007-BAD', '2bce503e5187707d65e2476fa79d00fcdbe856e9a95f8c2c8258c170b0beb267'),
    Source('RL14-14D003-AC', 'SL34-14D007-EFD', 'e3fa00384b8fc958586199364f81c135d38c10568e5aecab2fe140bd2c067f3a'),
    Source('RL14-14D003-AC', 'SL34-14D007-EAD', 'd4d0c531cc6f2f354f432d21436501c41e7075f6950fd1172c2cec7dcabc621f'),
    Source('RL14-14D003-AC', 'SL34-14D007-EED', '33393ff455d4ad97631170192c4b724ef2bd4b914fe2a95e024e9ce7cadf609d'),
    Source('RL14-14D003-AC', 'TL34-14D007-BCA', '9977f9b3a8ca9688a10daf1d8e646d38c9ccfdf6a63e6ebe5f43d796ac2ebfca'),
    Source('RL14-14D003-AC', 'TL34-14D007-BDA', '327a7de2ef06b7e62950e73bba7b51d87c2e23fcc51574d88770021d5e589be8'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099853516),
)


# Explorer 2025
LIMIT_EXPLORER_2025 = ModuleLimit(
  sources=(
    Source('V1MC-14D003-AA', 'V1MC-14D007-GAA', 'fbd97b8eb2de44c7f2f3917100f26c687fd23303636ba0e329d4cc2ddd7ebc77'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-ABB', '1937f0bbb64c0d275955f91b519a88d5eaab655fc71b21096ee38cc5fafe17f3'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-CBB', 'f04e1c6da262a7cbe03a69b191f7bbebda404a403c23977eed449b7307038e5b'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-CCB', 'ccbed7c9ae3d3204945521d49d8eef6715b0cd4b6798b12f378e089843277141'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-FAB', '9a23505885415e5e32ac012ef718f20e47f74a78b838e9f79ba748f940914417'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099975586),
)


# Explorer 2026
LIMIT_EXPLORER_2026 = ModuleLimit(
  sources=(
    Source('R1MC-14D003-AH', 'T1MC-14D007-ABC', 'f9e2b43497658198d7551a972527697911c94879316009f57d2556d1c172739f'),
    Source('R1MC-14D003-AH', 'T1MC-14D007-FAB', 'b3bc98affb06ba966ee8a1791e7231571e1cdaa47e34b83e260684665b0c8f39'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099975586),
)


# Mustang 2025
LIMIT_MUSTANG_2025 = ModuleLimit(
  sources=(
    Source('SR3C-14D003-AA', 'SR3C-14D007-AA', '4c4f13acc2ab2e4939630fadedd6c31ca782d66c74ecc6482418575aff5633e6'),
    Source('SR3C-14D003-AA', 'SR3C-14D007-DA', '9a2756e94a17d880770a6192c5b1f5f155f20ab6a584862ca1340f74815dcf93'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 2.5, 2.1999512, 2.0, 0.099853516),
)


# Mustang Mach-E 2025
LIMIT_MACHE_2025 = ModuleLimit(
  sources=(
    Source('SJ9C-14D003-AD', 'SJ9C-14D007-AAF', 'f452bc5d9e5b5a246b3d3e2d7f2c4618fd3d26199e0ea3c7f13d0162ce52f715'),
    Source('SJ9C-14D003-AD', 'SJ9C-14D007-ABG', 'd4a25b145d976ef7c9123cb5467f3c3e3fa4b3094fb57363b769eff2fc630ff5'),
    Source('SJ9C-14D003-AD', 'SJ9C-14D007-ADF', 'c580236f6a18ffe47731cec500215301539d643606e4593240df812ba8bde382'),
    Source('SJ9C-14D003-BA', 'SJ9C-14D007-CAA', 'db2f89230266f831d8e3a1ad16ea50b5234ab62d9daff4d851526ce3836d3ef4'),
    Source('SJ9C-14D003-BA', 'SJ9C-14D007-CBA', 'c99ad3ab179bd91497dfe2506dc50a8fb021a165a739e7ab297ce2cbdfa942cb'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 2.0, 0.0),
)


# Mustang Mach-E 2021-22
LIMIT_MACHE_2021 = ModuleLimit(
  sources=(
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-ANA', '8a146a429e0779b9d1edd91127d37c037f03c6a5e33d356fb9bf4a207b6e55da'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-AMA', 'abe5d97cb356e99ed38c54403fc3cc589164209e6e6080d5ddd9e7f869afb03f'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-ARA', '3c259d8e9988391c18ecda40bdff26043433dea9e3cd4736ab99ee479a56719a'),
    Source('LJ9C-14D003-HA', 'LJ9C-14D007-KNB', '44bbe51602f7bd647e14bc31abb7404736b360d7c0152d9a76ea2680dea1d6f6'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 1.1999512, 0.0),
)


# Mustang Mach-E 2023-24
LIMIT_MACHE_2023 = ModuleLimit(
  sources=(
    Source('LJ9C-14D003-FA', 'LJ9C-14D007-VDA', '55a922ef1689e71624de53ac69172a84bcbca841a95f1aeedc12563ce38c6676'),
    Source('LJ9C-14D003-FA', 'LJ9C-14D007-VBA', '6a48dbfdc9588f3aa6fb264df7aa6995ee639768a7f790e0a03a6629c6b9de4a'),
    Source('LJ9C-14D003-FA', 'LJ9C-14D007-VAA', '5aca134a80525999bf06631e3c0ef4f31ad04718c07d09449037dda9066cc1cb'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 1.1999512, 0.0),
)


# Bronco Sport 2025
LIMIT_BRONCO_SPORT_2025 = ModuleLimit(
  sources=(
    Source('RZ1C-14D003-AC', 'RZ1C-14D007-AAF', 'eeb27e0a2d07e4cd378904e93fe2993f771d5b93a90d75f787606f29ff6d85a8'),
    Source('SZ1C-14D003-AE', 'SZ1C-14D007-AAG', 'ba51c07fe6e52725a5c5d50622de5d3fa642a80b2d488a6b443a66212b7d5fb7'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(3.0, 3.0, 3.0, 3.0, 3.0, 3.0, 2.0, 0.0),
)


# Escape 2025
LIMIT_ESCAPE_2025 = ModuleLimit(
  sources=(
    Source('PZ11-14D003-FC', 'PZ11-14D007-EAD', 'eb9b3f5dff471d3391ded30c90b305eed80a17202f307039269a600912de3224'),
  ),
  speeds_kph=(0.0, 15.0, 30.0, 60.0, 100.0, 130.0, 160.0, 220.0),
  lat_accel=(2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 2.5999756, 1.1999512, 0.0),
)


# Ranger 2024-25
LIMIT_RANGER = ModuleLimit(
  sources=(
    Source('RB3C-14D003-AA', 'RB3C-14D007-ECC', 'd03fcf939074f3ce1bd49541d7a2e9412c217fe9f2e38277618452da1ca5229c'),
    Source('RB3C-14D003-AA', 'RB3C-14D007-EEC', '8f49c72374d5612015404235f70fc0e4d899398dba19ebb01ea826c6fd38fde3'),
  ),
  speeds_kph=(0.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0),
  lat_accel=(2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512, 2.6999512),
)


# Maverick 2022-24
LIMIT_MAVERICK_2022 = ModuleLimit(
  sources=(
    Source('NZ6C-14D003-AL', 'NZ6C-14D007-ABD', '1697d092d4a6da7bd261bd8295389b0d0dc590896c2b1f7784cb9bf7929d019b'),
  ),
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 200.0),
  lat_accel=(2.3000488, 2.3000488, 2.3000488, 2.3000488, 2.3000488, 2.3000488, 1.1999512, 0.8000488),
)


# Mustang 2024
LIMIT_MUSTANG_2024 = ModuleLimit(
  sources=(
    Source('PR3C-14D003-AD', 'PR3C-14D007-BF', 'ab6d1239389cae8bbecbdef1f275cd958247638c4b7f7a0ad6c5b5df8b23d5eb'),
    Source('PR3C-14D003-AD', 'PR3C-14D007-EF', '4fa87449589a5a7bf299ad716d13ec4e056a9c09930f5c4a63385cbacd60d0fe'),
  ),
  speeds_kph=(0.0, 7.0, 18.0, 30.0, 60.0, 100.0, 160.0, 220.0),
  lat_accel=(2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 1.6999512, 0.010009766),
)


# fallback curve speed: the lowest of every limit above
LIMIT_FALLBACK_CURVE_SPEED = ModuleLimit(
  sources=(
    Source('ML3V-14D003-BD', 'ML34-14D007-EDL', '3cc28ac2cc31f34d559846b9996e6aa0fc33beba4e779ef4667f0f7ad76fe1c5'),
    Source('ML3V-14D003-BD', 'ML34-14D007-BDL', 'bc57dd18f2086610b8bf60ac36b7cf386b839f2625eca55101322ccbc4a9fbab'),
    Source('ML3V-14D003-BD', 'ML34-14D007-EAL', '99f34157b13117ac11f2a3de3c010b35013bb78f8fd8d8f9d0beb69edbd29f8e'),
    Source('RL38-14D003-AA', 'RL38-14D007-DD', '65fc3b1e0ef9e614239fd0170152a751362e25f75e07cfd5902d76508afa975d'),
    Source('RL38-14D003-AA', 'RL38-14D007-AD', '1e71c0dbe9ce8ae8e1cf354518d78fd4ba960f5872ea51bac5ea6f8de23eca60'),
    Source('RL14-14D003-AC', 'SL34-14D007-ECD', 'af777e584c02afb9fd7bb13288dc6e5410c60473d35b6daa21f031b3c9716e1a'),
    Source('RL14-14D003-AC', 'SL34-14D007-BCD', '1b12d1ee3f26a941b513248fc3605e6a8d05be145f6a99930435f15cc1489e3a'),
    Source('RL14-14D003-AC', 'SL34-14D007-CCD', '1baf2c4a0c1db45ec4363239caf7fe5337bd85b2b5e32e7648fe0bdb1944751d'),
    Source('RL14-14D003-AC', 'SL34-14D007-EBD', '49d21af5c6f37a83d4d139cdd6df3bf787ce618bc8110ad1f46b1b4fb8d6da37'),
    Source('RL14-14D003-AC', 'SL34-14D007-BAD', '2bce503e5187707d65e2476fa79d00fcdbe856e9a95f8c2c8258c170b0beb267'),
    Source('RL14-14D003-AC', 'SL34-14D007-EFD', 'e3fa00384b8fc958586199364f81c135d38c10568e5aecab2fe140bd2c067f3a'),
    Source('RL14-14D003-AC', 'SL34-14D007-EAD', 'd4d0c531cc6f2f354f432d21436501c41e7075f6950fd1172c2cec7dcabc621f'),
    Source('RL14-14D003-AC', 'SL34-14D007-EED', '33393ff455d4ad97631170192c4b724ef2bd4b914fe2a95e024e9ce7cadf609d'),
    Source('RL14-14D003-AC', 'TL34-14D007-BCA', '9977f9b3a8ca9688a10daf1d8e646d38c9ccfdf6a63e6ebe5f43d796ac2ebfca'),
    Source('RL14-14D003-AC', 'TL34-14D007-BDA', '327a7de2ef06b7e62950e73bba7b51d87c2e23fcc51574d88770021d5e589be8'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-GAA', 'fbd97b8eb2de44c7f2f3917100f26c687fd23303636ba0e329d4cc2ddd7ebc77'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-ABB', '1937f0bbb64c0d275955f91b519a88d5eaab655fc71b21096ee38cc5fafe17f3'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-CBB', 'f04e1c6da262a7cbe03a69b191f7bbebda404a403c23977eed449b7307038e5b'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-CCB', 'ccbed7c9ae3d3204945521d49d8eef6715b0cd4b6798b12f378e089843277141'),
    Source('V1MC-14D003-AA', 'V1MC-14D007-FAB', '9a23505885415e5e32ac012ef718f20e47f74a78b838e9f79ba748f940914417'),
    Source('R1MC-14D003-AH', 'T1MC-14D007-ABC', 'f9e2b43497658198d7551a972527697911c94879316009f57d2556d1c172739f'),
    Source('R1MC-14D003-AH', 'T1MC-14D007-FAB', 'b3bc98affb06ba966ee8a1791e7231571e1cdaa47e34b83e260684665b0c8f39'),
    Source('SR3C-14D003-AA', 'SR3C-14D007-AA', '4c4f13acc2ab2e4939630fadedd6c31ca782d66c74ecc6482418575aff5633e6'),
    Source('SR3C-14D003-AA', 'SR3C-14D007-DA', '9a2756e94a17d880770a6192c5b1f5f155f20ab6a584862ca1340f74815dcf93'),
    Source('SJ9C-14D003-AD', 'SJ9C-14D007-AAF', 'f452bc5d9e5b5a246b3d3e2d7f2c4618fd3d26199e0ea3c7f13d0162ce52f715'),
    Source('SJ9C-14D003-AD', 'SJ9C-14D007-ABG', 'd4a25b145d976ef7c9123cb5467f3c3e3fa4b3094fb57363b769eff2fc630ff5'),
    Source('SJ9C-14D003-AD', 'SJ9C-14D007-ADF', 'c580236f6a18ffe47731cec500215301539d643606e4593240df812ba8bde382'),
    Source('SJ9C-14D003-BA', 'SJ9C-14D007-CAA', 'db2f89230266f831d8e3a1ad16ea50b5234ab62d9daff4d851526ce3836d3ef4'),
    Source('SJ9C-14D003-BA', 'SJ9C-14D007-CBA', 'c99ad3ab179bd91497dfe2506dc50a8fb021a165a739e7ab297ce2cbdfa942cb'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-ANA', '8a146a429e0779b9d1edd91127d37c037f03c6a5e33d356fb9bf4a207b6e55da'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-AMA', 'abe5d97cb356e99ed38c54403fc3cc589164209e6e6080d5ddd9e7f869afb03f'),
    Source('LJ9C-14D003-GA', 'LJ9C-14D007-ARA', '3c259d8e9988391c18ecda40bdff26043433dea9e3cd4736ab99ee479a56719a'),
    Source('LJ9C-14D003-HA', 'LJ9C-14D007-KNB', '44bbe51602f7bd647e14bc31abb7404736b360d7c0152d9a76ea2680dea1d6f6'),
    Source('LJ9C-14D003-FA', 'LJ9C-14D007-VDA', '55a922ef1689e71624de53ac69172a84bcbca841a95f1aeedc12563ce38c6676'),
    Source('LJ9C-14D003-FA', 'LJ9C-14D007-VBA', '6a48dbfdc9588f3aa6fb264df7aa6995ee639768a7f790e0a03a6629c6b9de4a'),
    Source('LJ9C-14D003-FA', 'LJ9C-14D007-VAA', '5aca134a80525999bf06631e3c0ef4f31ad04718c07d09449037dda9066cc1cb'),
    Source('RZ1C-14D003-AC', 'RZ1C-14D007-AAF', 'eeb27e0a2d07e4cd378904e93fe2993f771d5b93a90d75f787606f29ff6d85a8'),
    Source('SZ1C-14D003-AE', 'SZ1C-14D007-AAG', 'ba51c07fe6e52725a5c5d50622de5d3fa642a80b2d488a6b443a66212b7d5fb7'),
    Source('PZ11-14D003-FC', 'PZ11-14D007-EAD', 'eb9b3f5dff471d3391ded30c90b305eed80a17202f307039269a600912de3224'),
    Source('RB3C-14D003-AA', 'RB3C-14D007-ECC', 'd03fcf939074f3ce1bd49541d7a2e9412c217fe9f2e38277618452da1ca5229c'),
    Source('RB3C-14D003-AA', 'RB3C-14D007-EEC', '8f49c72374d5612015404235f70fc0e4d899398dba19ebb01ea826c6fd38fde3'),
    Source('NZ6C-14D003-AL', 'NZ6C-14D007-ABD', '1697d092d4a6da7bd261bd8295389b0d0dc590896c2b1f7784cb9bf7929d019b'),
    Source('PR3C-14D003-AD', 'PR3C-14D007-BF', 'ab6d1239389cae8bbecbdef1f275cd958247638c4b7f7a0ad6c5b5df8b23d5eb'),
    Source('PR3C-14D003-AD', 'PR3C-14D007-EF', '4fa87449589a5a7bf299ad716d13ec4e056a9c09930f5c4a63385cbacd60d0fe'),
  ),
  speeds_kph=(0.0, 7.0, 15.0, 18.0, 30.0, 60.0, 100.0, 130.0, 160.0, 200.0, 220.0),
  lat_accel=(2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 1.75, 1.1999512, 0.39998373, 0.0),
)


# The rows, in table order
ROWS = (
  ModuleRow(
    vehicle='F-150 2021-23', level='full', note='ml3v-bd-firmware',
    pairs=(
      ('ML3V-14D003-BD', 'ML34-14D007-EDL'),
      ('ML3V-14D003-BD', 'ML34-14D007-BDL'),
      ('ML3V-14D003-BD', 'ML34-14D007-EAL'),
    ),
    preview=PREVIEW_F150_2021, limit=LIMIT_F150_2021, t_start=2.0,
    evidence='executed',
    basis='BD: whole lateral step, state machine and output modeled; T max at start (modeled from start-up); EAL run, as BDL',
    path_angle=True, path_angle_run='whole lateral step, state machine free; inactive frame', panda_curve=1, ramp_type=0,
    lent='', panda_limit=1, panda_bound=1, at_once=True,
  ),
  ModuleRow(
    vehicle='F-150 Lightning', level='full', note='rl38-firmware',
    pairs=(
      ('RL38-14D003-AA', 'RL38-14D007-DD'),
      ('RL38-14D003-AA', 'RL38-14D007-AD'),
    ),
    preview=PREVIEW_F150_2021, limit=LIMIT_LIGHTNING, t_start=2.0,
    evidence='executed',
    basis='RL38 + AC + DD / AD: lateral and limiter tasks from start-up, state machine free',
    path_angle=True, path_angle_run='whole lateral step from start-up; inactive frame', panda_curve=1, ramp_type=0,
    lent='', panda_limit=1, panda_bound=1, at_once=True,
  ),
  ModuleRow(
    vehicle='Bronco Sport 2025', level='full', note='rz1c-firmware',
    pairs=(
      ('RZ1C-14D003-AC', 'RZ1C-14D007-AAF'),
      ('SZ1C-14D003-AE', 'SZ1C-14D007-AAG'),
    ),
    preview=None, limit=LIMIT_BRONCO_SPORT_2025, t_start=None,
    evidence='executed',
    basis='modeled on RZ1C-AAF and SZ1C-AAG',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=2, panda_bound=2,
  ),
  ModuleRow(
    vehicle='Escape 2025', level='full', note='rz1c-firmware',
    pairs=(
      ('PZ11-14D003-FC', 'PZ11-14D007-EAD'),
    ),
    preview=None, limit=LIMIT_ESCAPE_2025, t_start=None,
    evidence='executed',
    basis='modeled on PZ11-FC with EAD',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=3, panda_bound=3,
  ),
  ModuleRow(
    vehicle='Mustang 2025', level='curvature', note='sr3c-firmware',
    pairs=(
      ('SR3C-14D003-AA', 'SR3C-14D007-AA'),
      ('SR3C-14D003-AA', 'SR3C-14D007-DA'),
    ),
    preview=None, limit=LIMIT_MUSTANG_2025, t_start=None,
    evidence='executed',
    basis='SR3C + AB + AA / DA: lateral and limiter tasks from start-up, state machine free',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=1, panda_bound=4,
  ),
  ModuleRow(
    vehicle='Mustang Mach-E 2025', level='curvature', note='sj9c-firmware',
    pairs=(
      ('SJ9C-14D003-AD', 'SJ9C-14D007-AAF'),
      ('SJ9C-14D003-AD', 'SJ9C-14D007-ABG'),
      ('SJ9C-14D003-AD', 'SJ9C-14D007-ADF'),
      ('SJ9C-14D003-BA', 'SJ9C-14D007-CAA'),
      ('SJ9C-14D003-BA', 'SJ9C-14D007-CBA'),
    ),
    preview=None, limit=LIMIT_MACHE_2025, t_start=None,
    evidence='executed',
    basis='modeled on SJ9C-AD with AAF, ABG and ADF; SJ9C-BA with CAA on its own; CBA run, as CAA',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=2, panda_bound=2,
  ),
  ModuleRow(
    vehicle='Mustang Mach-E 2023-24', level='curvature', note='lj9c-firmware',
    pairs=(
      ('LJ9C-14D003-FA', 'LJ9C-14D007-VDA'),
      ('LJ9C-14D003-FA', 'LJ9C-14D007-VBA'),
      ('LJ9C-14D003-FA', 'LJ9C-14D007-VAA'),
    ),
    preview=None, limit=LIMIT_MACHE_2023, t_start=None,
    evidence='executed',
    basis='LJ9C-FA with VDA run, equal to GA; VBA and VAA run (VAA: VBA but its PID tables)',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=3, panda_bound=3,
  ),
  ModuleRow(
    vehicle='Explorer 2020-24', level='full', note='explorer-firmware',
    pairs=(
      ('M1MC-14D003-AC', 'MB5C-14D007-BD'),
      ('L1MC-14D003-AL', 'MB5C-14D007-BA'),
      ('P1MC-14D003-AA', 'PB5C-14D007-NB'),
      ('L1MC-14D003-AL', 'LB5C-14D007-BM'),
    ),
    preview=PREVIEW_EXPLORER_2020, limit=None, t_start=0.0,
    evidence='executed',
    basis='M1MC-AC + MB5C-BD, P1MC-AA + PB5C-NB, L1MC-AL + LB5C-BM from start-up, whole step, two models; L1MC-AL + MB5C-BA; T 0',
    path_angle=True, path_angle_run='whole step; inactive (M1MC-AC, P1MC-AA); L1MC-BA; Aviator data files', panda_curve=2, ramp_type=2,
    lent='', panda_limit=4, panda_bound=5,
  ),
  ModuleRow(
    vehicle='Maverick 2022-24', level='full', note='nz6c-firmware',
    pairs=(
      ('NZ6C-14D003-AL', 'NZ6C-14D007-ABD'),
    ),
    preview=PREVIEW_MAVERICK_2022, limit=LIMIT_MAVERICK_2022, t_start=5.0,
    evidence='executed',
    basis='NZ6C-AL from power-up with NZ6C-14D007-ABD, whole lateral step, two engines; T max from the first step',
    path_angle=True, path_angle_run='whole step from power-up; inactive (NZ6C-AL with NZ6C-14D007-ABD)', panda_curve=3, ramp_type=2,
    lent='', panda_limit=5, panda_bound=6,
  ),
  ModuleRow(
    vehicle='Corsair, Escape and Bronco Sport 2020-22', level='full', note='lx6c-firmware',
    pairs=(
      ('LX6C-14D003-AL', 'LX6C-14D007-CAH'),
    ),
    preview=PREVIEW_LX6C, limit=None, t_start=5.0,
    evidence='executed',
    basis="NZ6C-AL's code (LX6C-AL differs in two part-number strings and a checksum) from power-up with LX6C-14D007-CAH",
    path_angle=True, path_angle_run='whole step from power-up with CAH; inactive (LX6C-14D007-CAH)', panda_curve=4, ramp_type=2,
    lent='', panda_limit=4, panda_bound=7,
  ),
  ModuleRow(
    vehicle='F-150 2021-23, level BA', level='full', note='ml3v-ba-firmware',
    pairs=(
      ('ML3V-14D003-BA', 'ML34-14D007-BDE'),
    ),
    preview=PREVIEW_F150_2021_BA, limit=None, t_start=5.0,
    evidence='executed',
    basis='BA + BJ + BDE: lateral and limiter tasks from start-up, state machine free, on the C build',
    path_angle=True, path_angle_run='whole lateral step from start-up; inactive frame', panda_curve=5, ramp_type=3,
    lent='', panda_limit=4, panda_bound=8,
  ),
  ModuleRow(
    vehicle='Ranger 2024-25', level='full', note='rb3c-firmware',
    pairs=(
      ('RB3C-14D003-AA', 'RB3C-14D007-ECC'),
      ('RB3C-14D003-AA', 'RB3C-14D007-EEC'),
    ),
    preview=PREVIEW_RANGER, limit=LIMIT_RANGER, t_start=5.0,
    evidence='executed',
    basis='RB3C + ED + ECC from start-up; EEC run; no control 9.0 s after start-up; mode-1 limiter over 2.7 m/s^2',
    path_angle=True, path_angle_run='whole lateral step from start-up; inactive frame', panda_curve=6, ramp_type=2,
    lent='', panda_limit=6, panda_bound=9, at_once=True,
  ),
  ModuleRow(
    vehicle='Mustang 2024', level='full', note='pr3c-firmware',
    pairs=(
      ('PR3C-14D003-AD', 'PR3C-14D007-BF'),
      ('PR3C-14D003-AD', 'PR3C-14D007-EF'),
    ),
    preview=PREVIEW_MUSTANG_2024, limit=LIMIT_MUSTANG_2024, t_start=5.0,
    evidence='executed',
    basis='PR3C + AD + BF / EF from start-up; mode-1 limiter over 2.0 m/s^2',
    path_angle=True, path_angle_run='whole step from start-up; inactive frame; own task order', panda_curve=7, ramp_type=2,
    lent='', panda_limit=7, panda_bound=10,
  ),
  ModuleRow(
    vehicle='Mustang Mach-E 2021-22', level='full', note='lj9c-firmware',
    pairs=(
      ('LJ9C-14D003-GA', 'LJ9C-14D007-ANA'),
      ('LJ9C-14D003-GA', 'LJ9C-14D007-AMA'),
      ('LJ9C-14D003-GA', 'LJ9C-14D007-ARA'),
      ('LJ9C-14D003-HA', 'LJ9C-14D007-KNB'),
    ),
    preview=PREVIEW_MACHE_2021, limit=LIMIT_MACHE_2021, t_start=3.5,
    evidence='executed',
    basis='LJ9C-GA and -HA start-up, path law, state machine, output stage and limiter run; AMA run (ANA but its PID tables); path angle run on all four',
    path_angle=True, path_angle_run='whole step; lookup, states 4-5, large errors, inactive', panda_curve=8, ramp_type=0,
    lent='', panda_limit=3, panda_bound=11,
  ),
  ModuleRow(
    vehicle='F-150 2024-26', level='full', note='rl14-firmware',
    pairs=(
      ('RL14-14D003-AC', 'SL34-14D007-ECD'),
      ('RL14-14D003-AC', 'SL34-14D007-BCD'),
      ('RL14-14D003-AC', 'SL34-14D007-CCD'),
      ('RL14-14D003-AC', 'SL34-14D007-EBD'),
      ('RL14-14D003-AC', 'SL34-14D007-BAD'),
      ('RL14-14D003-AC', 'SL34-14D007-EFD'),
      ('RL14-14D003-AC', 'SL34-14D007-EAD'),
      ('RL14-14D003-AC', 'SL34-14D007-EED'),
      ('RL14-14D003-AC', 'TL34-14D007-BCA'),
      ('RL14-14D003-AC', 'TL34-14D007-BDA'),
    ),
    preview=PREVIEW_F150_2024, limit=LIMIT_F150_2024, t_start=2.1,
    evidence='executed',
    basis='RL14-AC library and limiter run on ECD, BCD, CCD, EBD, BCA, two engines byte for byte; BAD, EFD, EAD, EED, BDA as ECD; its 0x3D6 receive run',
    path_angle=True, path_angle_run='whole step; inactive, start (drive); receive', panda_curve=9, ramp_type=0,
    lent='', panda_limit=1, panda_bound=12,
  ),
  ModuleRow(
    vehicle='Transit and E-Transit 2024', level='not_supported', note='kk21-firmware',
    pairs=(
      ('KK21-14D003-AM', 'LK41-14D007-AH'),
      ('KK21-14D003-AM', 'NK41-14D007-BC'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='executed',
    basis='KK21-AM with LK41-AH from power-up: it takes no lane-centering request at all',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
  ModuleRow(
    vehicle='Maverick 2025', level='fallback', note='sj9c-firmware',
    pairs=(
      ('SZ1C-14D003-AE', 'SZ1C-14D007-AAD'),
      ('SZ1C-14D003-AE', 'SZ1C-14D007-AAE'),
      ('SZ1C-14D003-AE', 'SZ1C-14D007-ABE'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='read',
    basis="its program is the Bronco Sport 2025's; its own data files were never measured",
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
  ModuleRow(
    vehicle='Super Duty 2023', level='fallback', note='pc3c-firmware',
    pairs=(
      ('PC3C-14D003-BG', 'PC3C-14D007-DH'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='executed',
    basis='PC3C-BG with DH on its own: start-up, path law, rates, torque and mode rules',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
  ModuleRow(
    vehicle='Super Duty 2025', level='fallback', note='pc3c-firmware',
    pairs=(
      ('PC3C-14D003-BH', 'PC3C-14D007-UD'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='executed',
    basis="PC3C-BH with UD on its own: BG's law exactly",
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
  ModuleRow(
    vehicle='Aviator 2020-24', level='full', note='aviator-firmware',
    pairs=(
      ('M1MC-14D003-AC', 'MC5C-14D007-AD'),
      ('M1MC-14D003-AC', 'MC5C-14D007-CC'),
      ('M1MC-14D003-AC', 'MC5C-14D007-CD'),
      ('M1MC-14D003-AC', 'MC5C-14D007-DD'),
      ('P1MC-14D003-AA', 'PC5C-14D007-AB'),
      ('P1MC-14D003-AA', 'PC5C-14D007-CB'),
    ),
    preview=PREVIEW_AVIATOR_2020, limit=None, t_start=0.0,
    evidence='executed',
    basis='M1MC-AC + CD + MC5C-AD, -CC, -CD, -DD; P1MC-AA + CA + PC5C-AB, -CB: from start-up, whole step, two engines; T 0; T per curvature 20',
    path_angle=True, path_angle_run='P1MC; M1MC step; inactive, first frame, release', panda_curve=2, ramp_type=2,
    lent='', panda_limit=4, panda_bound=5,
  ),
  ModuleRow(
    vehicle='Explorer 2025', level='curvature', note='v1mc-firmware',
    pairs=(
      ('V1MC-14D003-AA', 'V1MC-14D007-GAA'),
      ('V1MC-14D003-AA', 'V1MC-14D007-ABB'),
      ('V1MC-14D003-AA', 'V1MC-14D007-CBB'),
      ('V1MC-14D003-AA', 'V1MC-14D007-CCB'),
      ('V1MC-14D003-AA', 'V1MC-14D007-FAB'),
    ),
    preview=None, limit=LIMIT_EXPLORER_2025, t_start=None,
    evidence='executed',
    basis='V1MC-AA + GAA: whole step engaged; 16-byte receive modeled; ABB, CBB, CCB, FAB equal',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=8, panda_bound=13,
  ),
  ModuleRow(
    vehicle='Explorer 2026', level='curvature', note='v1mc-firmware',
    pairs=(
      ('R1MC-14D003-AH', 'T1MC-14D007-ABC'),
      ('R1MC-14D003-AH', 'T1MC-14D007-FAB'),
    ),
    preview=None, limit=LIMIT_EXPLORER_2026, t_start=None,
    evidence='executed',
    basis='R1MC-AH + T1MC-ABC / FAB: whole step engaged; 16-byte receive modeled',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=8, panda_bound=13,
  ),
  ModuleRow(
    vehicle='F-150 2021-23, level BC (BDH)', level='fallback', note='ml3v-bc-firmware',
    pairs=(
      ('ML3V-14D003-BC', 'ML34-14D007-BDH'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='unread',
    basis='BC program modeled with another data file; ML34-14D007-BDH not measured: every row number is in it',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
  ModuleRow(
    vehicle='F-150 2021-23, level BC (BKH)', level='fallback', note='ml3v-bc-firmware',
    pairs=(
      ('ML3V-14D003-BC', 'ML34-14D007-BKH'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='unread',
    basis='BC program modeled with another data file; ML34-14D007-BKH not measured: every row number is in it',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
  ModuleRow(
    vehicle='F-150 2021-23, level BC (EAH)', level='fallback', note='ml3v-bc-firmware',
    pairs=(
      ('ML3V-14D003-BC', 'ML34-14D007-EAH'),
    ),
    preview=None, limit=None, t_start=None,
    evidence='unread',
    basis='BC program modeled with another data file; ML34-14D007-EAH not measured: every row number is in it',
    path_angle=False, path_angle_run='', panda_curve=0, ramp_type=0,
    lent='', panda_limit=0, panda_bound=0,
  ),
)

# The panda's lateral acceleration tables on CAN FD, by the index car init sends it (ModuleRow.panda_limit, 1-based):
# each the module's own mode-1 limit, executed, for every row whose table is that one point for point; None: a
# module with no limit of its own (executed), where the panda keeps comma's cap. The panda reads each at its lowest
# speed sample less 1 m/s and never above comma's cap (safety/ford_limit_tables.h)
PANDA_LIMITS = (LIMIT_F150_2021, LIMIT_BRONCO_SPORT_2025, LIMIT_ESCAPE_2025, None, LIMIT_MAVERICK_2022, LIMIT_RANGER, LIMIT_MUSTANG_2024, LIMIT_EXPLORER_2025,)

# The panda's bounds, by the number car init sends it (ModuleRow.panda_bound, 1-based; startup bits 7-11): each one
# (gain curve, CAN FD limit table) pair, PANDA_CURVES and PANDA_LIMITS 1-based, 0 for none (no path angle; comma's
# cap). Each number is assigned once and never reused or renumbered (the generator's registry, panda_bounds.json);
# safety/ford_bounds.h is the same table
PANDA_BOUNDS = (
  (1, 1),  # 1: PREVIEW_F150_2021, LIMIT_F150_2021
  (0, 2),  # 2: no curve, LIMIT_BRONCO_SPORT_2025
  (0, 3),  # 3: no curve, LIMIT_ESCAPE_2025
  (0, 1),  # 4: no curve, LIMIT_F150_2021
  (2, 4),  # 5: PREVIEW_EXPLORER_2020, comma's cap
  (3, 5),  # 6: PREVIEW_MAVERICK_2022, LIMIT_MAVERICK_2022
  (4, 4),  # 7: PREVIEW_LX6C, comma's cap
  (5, 4),  # 8: PREVIEW_F150_2021_BA, comma's cap
  (6, 6),  # 9: PREVIEW_RANGER, LIMIT_RANGER
  (7, 7),  # 10: PREVIEW_MUSTANG_2024, LIMIT_MUSTANG_2024
  (8, 3),  # 11: PREVIEW_MACHE_2021, LIMIT_ESCAPE_2025
  (9, 1),  # 12: PREVIEW_F150_2024, LIMIT_F150_2021
  (0, 8),  # 13: no curve, LIMIT_EXPLORER_2025
)

# The strategies whose module sends its lane-centering status on 0x417 (TrailerAid_Data2) byte 2 (bits 2-4 the
# control status, bits 5-6 the limit status), not on 0x3CC; each with what that rests on
LIMIT_STATUS_ON_0X417 = (
  # measured: 2,263 frames of one drive
  'L1MC-14D003-AL',
  # modeled: the module's limit status on CAN id 0x417, 1000 ms and on change
  'M1MC-14D003-AC',
)

# The panda's gain curves, by the index car init sends it (ModuleRow.panda_curve, 1-based), and each one's T when
# its module starts: the lowest of its rows' t_start
PANDA_CURVES = (
  PREVIEW_F150_2021,
  PREVIEW_EXPLORER_2020,
  PREVIEW_MAVERICK_2022,
  PREVIEW_LX6C,
  PREVIEW_F150_2021_BA,
  PREVIEW_RANGER,
  PREVIEW_MUSTANG_2024,
  PREVIEW_MACHE_2021,
  PREVIEW_F150_2024,
)
PANDA_CURVES_T_START = (2.0, 0.0, 5.0, 5.0, 5.0, 5.0, 5.0, 3.5, 2.1)
# and each one's gain margin: the least that covers every row on it, its module's K2 lookup and speed reading (the
# generator's MARGIN_BASIS), rounded up to the hundredth
PANDA_CURVES_MARGIN = (1.1, 1.01, 1.09, 1.1, 1.1, 1.08, 1.12, 1.1, 1.13)
# what each margin rests on, per row of its curve: (row, its K2 lookup's worst ratio to the float lookup, its speed
# chain: 'bd' executed on BD, None not run: the 6 %% allowance); tests/test_limits.py derives each margin from it
PANDA_CURVES_MARGIN_BASIS = (
  (('F-150 2021-23', 1.0045, 'bd'), ('F-150 Lightning', 1.0045, None),),
  (('Explorer 2020-24', 1.0000002, None), ('Aviator 2020-24', 1.0000002, None),),
  (('Maverick 2022-24', 1.0000002, None),),
  (('Corsair, Escape and Bronco Sport 2020-22', 1.0000002, None),),
  (('F-150 2021-23, level BA', 1.0000002, None),),
  (('Ranger 2024-25', 1.0000002, None),),
  (('Mustang 2024', 1.0000002, None),),
  (('Mustang Mach-E 2021-22', 1.0026, None),),
  (('F-150 2024-26', 1.0079, None),),
)
