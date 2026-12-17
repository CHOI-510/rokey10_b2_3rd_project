# 에셋 선정

기준 ROS 통합 장면의 로봇은 `environment_setting_robot1_nav_05.usd` 안에 있다. 일체형 홈 부품은 #52의 gripper/suction pedestal 파일이며, 기본 관제 장면은 `pedestal: column`으로 별도 평판을 생성한다. 트레이 홈 사용 시 팔·씬·적재·재파지 계약과 물리를 별도로 확인해야 한다. #111의 장면 수정은 정리대 높이와 공구상자 좌표 변경이다.

물리 파라미터, 외부 로봇 원본 및 USD/URDF 일치 여부는 UNVERIFIED다.

OpenUSD 26.11: 기본 장면의 로컬 USD 의존성은 해석됐다. Isaac MDL 5건과 장비 데모의 옛 재질·텍스처는 UNVERIFIED다. 로컬 절대 경로의 외부 원본은 미확보 상태다.

| ID | 카탈로그 파일 | 원본 변경 커밋 | 현재 SHA-256 |
|---|---|---|---|
| repair_shop | `environment/repair_shop/environment_setting_robot1_nav_05.usd` | `104117589c7d` | `2838296e6abb2207f593c8fba03c46deb1d4ada8bf01c621dd8cf9f859c15b68` |
| shop_design | `environment/repair_shop/shop_design.usda` | `0942dd033219` | `0cf102af81d6ea62e09d66b3b425071434eadd254fe7890141bd10a49cf66e4e` |
| pedestal_gripper | `robots/mobile_manipulator/tray/pedestal_gripper.usda` | `ddb9538db2e6` | `29154d26ba981d163bdcdf15ed24d40fe4fea121d42a7b93815e173dfdc900d5` |
| pedestal_suction | `robots/mobile_manipulator/tray/pedestal_suction.usda` | `ddb9538db2e6` | `699c160c6c5b26f8bbd4dae63b1a0520cdb098c53931be732dbb6a1b6f07ef1f` |
| lift_demo | `equipment/lift/repair_world_12.11.usd` | `2f114a3b8af5` | `af520a43e2289615ddbb68b6e1569d791a68f453c0736f808b9111f26047968b` |
| toolbox_A | `objects/toolbox_A/Toolbox_A_Gripper.usda` | `bf15de0670c7` | `e39b34c0aad2bc6a2a5f006d58c0a2845e6e0bd1696d07c495869bc3a44f6bdb` |
| toolbox_B | `objects/toolbox_B/Toolbox_B_Gripper.usda` | `bf15de0670c7` | `6af3401548a1834369e05ce81d8356c3d90a4cbf63219036981b43cedb3e427d` |
| engine_oil | `objects/engine_oil/Oil_Canister.usda` | `25a6976d8db4` | `fa75bae101b985f5b3c761cbdf87377600d57b2c318eeb9d5f0fbc40c50ad6e0` |
| washer_fluid | `objects/washer_fluid/WasherFluid_Graspable.usda` | `25a6976d8db4` | `797d44d8ade679c43fbaa277beae27a77572fb21033a40f0c83714abcab1bf00` |
| front_bumper | `objects/bumper/Front_Bumper.usd` | `c2cb78d0ea9f` | `dacd52a2a992fbd734b64a492dc72c751cc6580cbdc7366d62b2cbc5dd75f193` |
| rear_bumper | `objects/bumper/Rear_Bumper.usd` | `08f062f55611` | `bde76cd101611333e2f1cc6c52c7df6cbe1c0c2748db7f4126684edccbb66c38` |
| car | `equipment/vehicle/Sonata_Maintenance_V5.usda` | `2f114a3b8af5` | `d0d6d81892337f9ceb691a9cbc1a5fd1f58b5aa54f86bee4116db56c94abeab8` |
| car_lift | `equipment/lift/car-lift.usdc` | `2f114a3b8af5` | `1321fe1cbc9c2c5e9fed400d199c8f9fb40f6ec4c0e4b528eff7114d6ed4a9dc` |
| wrench | `objects/legacy/spanner_Wrench.usda` | `2f114a3b8af5` | `4fb56aac18cb837ad15ddae33a5f388cc944de7527fc85cde210f1b8ff262f56` |
