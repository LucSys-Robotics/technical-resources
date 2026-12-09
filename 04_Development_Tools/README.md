# Development Tools and Tests

[Tools](Tools/) · [Tests](Tests/)

From the repository root, run `python3 -m unittest discover -s 04_Development_Tools/Tests -v`.

`python3 04_Development_Tools/Tools/sync_robot_resources.py --check` checks the pinned legacy download copies retained during storefront migration. It does not designate those copies as the maintained source. Do not regenerate duplicate downloads when adding new resources; use the product guides and existing Releases.
