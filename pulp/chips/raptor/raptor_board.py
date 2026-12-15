#
# Copyright (C) 2026 ETH Zurich, University of Bologna and Fondazione ChipsIT
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#

# Authors: Alessandro Nadalini, UNIBO (alessandro.nadalini3@unibo.it)

import os

import gvsoc.systree
import gvsoc.runner

from gvrun.parameter import TargetParameter

from pulp.chips.raptor.raptor_soc import RaptorSoc

class RaptorBoard(gvsoc.systree.Component):
    def __init__(self, parent, name:str, parser, options):
        super().__init__(parent, name, options=options)

        # This declares a target parameter which can be set on the command-line using the
        # --param option when using gvrun script
        TargetParameter(
            self, name='weights_path', value=None, description='Path to the weights file to be loaded',
            cast=str
        )

        TargetParameter(
            self, name='binary', value=None, description='Binary to be loaded and started',
            cast=str
        )

        TargetParameter(
            self, name='pcm_readout_noise_sigma_lsb', value=0.0, cast=float,
            description='Sigma of the Gaussian noise of each PCM output at each MVM, in LSB of the output'
        )

        TargetParameter(
            self, name='pcm_programming_error_sigma', value=0.0, cast=float,
            description='Sigma of the fixed Gaussian error of each PCM cell, as a fraction of the largest weight'
        )

        TargetParameter(
            self, name='pcm_cell_read_noise_sigma', value=0.0, cast=float,
            description='Sigma of the Gaussian noise of each PCM cell at each MVM, as a fraction of the largest weight'
        )

        TargetParameter(
            self, name='pcm_noise_seed', value=0, cast=int,
            description='Seed of the PCM noise'
        )

        weights_path = None

        # When using gvsoc script, keep getting the binary using the --binary option
        binary = None
        if os.environ.get('USE_GVRUN') is None:
            [args, __] = parser.parse_known_args()
            binary = args.binary

        # Soc model
        self.soc = RaptorSoc(self, 'raptor-soc', parser, binary, weights_path)

    def configure(self):
        # We configure the loader binary now in the configure steps since it is coming from
        # a parameter which can be set either from command line or from the build process
        binary = self.get_parameter('binary')
        weights_path = self.get_parameter('weights_path')
        if binary is not None:
            self.soc.loader.set_binary(binary)
        if weights_path is not None:
            self.soc.set_weights_path(weights_path)
        self.soc.set_pcm_noise(
            readout_noise_sigma_lsb=float(self.get_parameter('pcm_readout_noise_sigma_lsb')),
            programming_error_sigma=float(self.get_parameter('pcm_programming_error_sigma')),
            cell_read_noise_sigma=float(self.get_parameter('pcm_cell_read_noise_sigma')),
            noise_seed=int(self.get_parameter('pcm_noise_seed')))

    def handle_binary(self, binary):
        # This gets called when an executable is attached to a hierarchy of components containing
        # this one
        self.set_parameter('binary', binary)

class Target(gvsoc.runner.Target):
    def __init__(self, parser, options): 
        super(Target, self).__init__(parser, options, model=RaptorBoard, description="Raptor board")