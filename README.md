# BlindSpotFuzz

A fuzzy testing framework focused on the detection and analysis of blind spots, designed to improve the safety and reliability of Autonomous Driving Systems (ADS) through enhanced scenario-based testing.

## INSTALL

In this section we will be discussing steps to replicate the results discussed in the paper

### INSTALLING Baidu Apollo

1. Download the version of Apollo 7.0 from https://doi.org/10.5281/zenodo.7622089

2. At the root directory of Baidu Apollo, create directories `data`, `data/log`, `data/bag`, `data/core` by running `mkdir data data/log data/bag data/core`

3. At the root directory of Baidu Apollo, start up Apollo container via `./docker/scripts/dev_start.sh -l`

4. Find the name of the container via `docker ps -a`

5. Enter the container in root mode via `docker exec -it apollo_dev_your_name /bin/bash`

> Remember to replace `apollo_dev_your_name` with the container's actual name

6. In the container, build Apollo via `./apollo.sh build`

Remember these steps are done once, you done need to repeat them.

### INSTALLING BlindSpotFuzz

1. Install the required Python libraries via `pip install -r requirements.txt`

> If you run into issues when installing Shapely library, please first run `sudo apt-get install libgeos-dev` to install its dependencies.

2. Replace location of directories in `config.py`

   ```python
   APOLLO_ROOT  = '/xxx/xxx/apollo'
   ```

3. Start the framework via `python main_ga.py`

> After running for extended period of time, you should see record file of scenarios generated under `data/records`. This is also the step to replicate the results presented in the paper.

3. You can test the occlusion module via `python test_blindspot.py`

> Make sure to change `town02` in `HD_MAP_PATH` with `borregas_ave` in `config.py` file.

> You should start seeing 3 Apollo instances being started and the scenario is visualizable via a browser. By switching between them you can see the effect of the occlusion. Each instance's URL is provided for visualization in the terminal.