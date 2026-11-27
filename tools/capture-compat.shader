// Shader aliases for captures: stock Quake 3 names that community maps use
// and that OpenArena does not ship, mapped onto OpenArena art. Loaded from
// the capture's base game, below the mod, by tools/movement-capture.c.

// kragle-funrun. OpenArena has the bubctf1 shader but not its images.
textures/skyboxes/bubctf1_skybox_8192
{
	qer_editorimage env/earthsky/earthsky_ft.jpg
	surfaceparm noimpact
	surfaceparm nolightmap
	surfaceparm sky
	skyParms env/earthsky/earthsky 1024 -
}
