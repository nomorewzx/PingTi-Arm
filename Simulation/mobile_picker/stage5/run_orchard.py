"""Run the right-offset mast in the two-camera orchard scene."""
import argparse
from layout import HERE
from run_checked import main

if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--name',default='forward_rest')
    main(parser.parse_args(),HERE)
