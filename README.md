<p align="center">
  <img src="logo.png" alt="Laplace logo" width="160" />
</p>

# Laplace

**Laplace** is a fork of [**Auto Pathing Tool (APT)**](https://github.com/aliakigreque/APT) by **aliaky**.

A free Geode mod for Geometry Dash 2.2091 (Windows) that finds by itself how to beat a level. It simulates the game's
physics, searches the simulation for the clicks that beat the level, and plays them in the real game. A tick by tick
path editor (F3) lets you correct the bot and let it go on from there.

This fork adds conflict-safe built-in TPS bypass (`<240`, `>240`, and decimal TPS), two-phase death-gimmick solving,
RNG seed logging, toggleable human-like clicking and anti-secret-way modes, broader GD 2.2091 level coverage, and
major cold-load/search performance optimizations.

How to use it: [about.md](about.md). Original APT changes: [changelog.md](changelog.md).

## Credits

Laplace is built on top of [Auto Pathing Tool (APT)](https://github.com/aliakigreque/APT), originally created by
**aliaky**. If you find this tool useful, please consider supporting the original creator on
[Ko-fi](https://ko-fi.com/aliaky).

## Installation

### Update GD to 2.2091
The mod is made for the current Steam version of the game (2.2091). If you had blocked Steam updates to stay on
2.2081: in C:\Program Files (x86)\Steam\steamapps, right click appmanifest_322170.acf > Properties > untick
Read-only > OK, then let Steam update the game (or use Verify integrity of game files).

### Install Geode 6.1.0
Use the installer from https://geode-sdk.org/, then launch the game once.

### Install the mod
Put `danmu1ji.laplace.geode` (from [Releases](https://github.com/danmu1ji/Laplace/releases) or CI build artifacts) in
C:\Program Files (x86)\Steam\steamapps\common\Geometry Dash\geode\mods
and restart the game. Open a level and press F1 to open the menu.

### Good to know
• Don't use other mods that change the physics or the inputs at the same time (Click Between Frames, speedhack, noclip, other bots, or another mod's TPS bypass). Laplace includes its own built-in TPS bypass (supports <240, >240, and decimal TPS) and automatically defers without patching if another TPS or CBF mod already modified Geometry Dash.

## Terms and conditions

Because Laplace is a fork of [Auto Pathing Tool (APT)](https://github.com/aliakigreque/APT), the original creator's terms
and conditions apply. By installing or using Laplace you accept these terms:

1. **Free, personal use.** The mod is free. You may use it for showcases, playtesting, creating and editing macros.
2. **No commercial use.** The mod, its code, and the way it works (finding and playing a level's path by searching a
   simulation of the game, live or ahead of time) may not be used for any commercial purpose without written
   permission from the original author (aliaky). This includes selling it or access to it, bundling it or a copy or
   reimplementation of it in a paid or subscription mod menu, bot or tool, and using it to attract customers to a paid
   product. Collaborations can be considered after discussion: contact the original author on Discord.
3. **No redistribution as your own.** Do not publish modified or repackaged versions under the original APT name or as
   your own work. Always credit [APT](https://github.com/aliakigreque/APT) by aliaky.
4. **Your responsibility.** Bot completions break the rules of leaderboards and of many communities, and can lead to
   removed scores or banned accounts. Use Safe mode (on by default) and do not submit bot results as your own play.
5. **No warranty.** The mod is provided as is, without any warranty. The authors are not liable for any damage, data
   loss, or account action that comes from using it.
6. These terms may change with new versions of the original mod.

## Support

- Bugs and issues for this fork: [danmu1ji/Laplace Issues](https://github.com/danmu1ji/Laplace/issues)
- Original APT project: [aliakigreque/APT](https://github.com/aliakigreque/APT)
- Original APT community: [Discord](https://discord.gg/S4QzXYf65G)
- Support the original creator (aliaky): [Ko-fi](https://ko-fi.com/aliaky)
