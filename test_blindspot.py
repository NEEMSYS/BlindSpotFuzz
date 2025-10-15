from apollo.ApolloContainer import ApolloContainer
from config import APOLLO_ROOT, HD_MAP_PATH
from framework.scenario import Scenario
from hdmap.MapParser import MapParser
from framework.scenario.ScenarioRunner import ScenarioRunner
from framework.scenario.ad_agents import ADSection, ADAgent
from framework.scenario.pd_agents import PDSection
from framework.scenario.tc_config import TCSection

from secrets import choice

ma = MapParser(HD_MAP_PATH)

x = Scenario(
    ad_section=ADSection(
        [
            # ADAgent(['lane_12', 'lane_15'], 0, 40, 0),
            # ADAgent(['lane_11', 'lane_15'], 3, 40, 0),
            # ADAgent(['lane_10', 'lane_15'], 6, 40, 0),
            ADAgent(['7_0_1', '1_0_-1'], 10, 50, 0),
        ]
    ),
    pd_section=PDSection.get_one(),
    tc_section=TCSection.get_one())

containers = [ApolloContainer(
    APOLLO_ROOT, f'ROUTE_{x}') for x in range(3)]
for ctn in containers:
    print(f'{ctn.container_name}: starting')
    ctn.start_instance()
    ctn.start_dreamview()
    print(f'Dreamview at http://{ctn.ip}:{ctn.port}')

srunner = ScenarioRunner(containers)
x.gid = 0
x.cid = 0

g_name = f'Generation_{x.gid:05}'
s_name = f'Scenario_{x.cid:05}'
srunner = ScenarioRunner.get_instance()
srunner.set_scenario(x)
srunner.init_scenario()
srunner.run_scenario(g_name, s_name, False)
