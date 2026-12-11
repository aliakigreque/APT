# v1.1.0
- Updated for Geometry Dash 2.2091 and Geode 6.1.0 (2.2081 is no longer supported).
- Levels fixed : Orbit (kinda), harvester, Sawdust and more.
- The simulator follows the 2.2091 changes: timers that ignore time warp, timers with a speed other than 1, and group parents.
- Simulator fixes: optimized objects, linked objects of area and advanced follow triggers, player groups, and the start camera rules of an attempt.
- The new start options of 2.209 (vertical speed, start group, mirror, free mode, player 2 group) and the spawn limit are simulated.
- Start positions: the bot, the search and the recordings start from the start position the game uses (a start position switcher works too).

# v1.0.1
- Level fixed : LIMBO, flamewall, Pixelated Kisses, forest of spikes, bell, green bullet, mystic and more.
- The search can now detect far counters that turn obstacle on.
- When obstacles block the way, the search now follow the trigger chain and finds the one that toggles them.
- Item comparison triggers that open the way are now treated as goals
- toggle orbs that deletes obstacles are now found way beforehand.
- various research rules fixed : a portal judged mortal is now priorised if required, speed and gamemode portals are now tried 4 times max, falling into the void is only allowed at the very end of a level with no end trigger, and parts of a level played to the left no longer count as being stuck.
- Creation of "decision zones" when keys, clicks orbs, etc, decide the outcome of a part, the game waits to find the good result before resuming. also added a longer wait time before those kind of zones.
- move triggers are now shared between states that only differ by an item or a counter. for better performance.
- various debug improvements.

# v1.0.0

- First release.
