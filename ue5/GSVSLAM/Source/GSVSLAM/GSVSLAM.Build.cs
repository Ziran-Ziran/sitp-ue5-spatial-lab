// Copyright Epic Games, Inc. All Rights Reserved.

using UnrealBuildTool;

public class GSVSLAM : ModuleRules
{
	public GSVSLAM(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(new string[] {
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore"
		});

		// RenderCore: FRenderTarget / FReadSurfaceDataFlags.
		// RHI: FlushRenderingCommands.
		// ImageWrapper: PNG encoding.
		PrivateDependencyModuleNames.AddRange(new string[] {
			"RenderCore",
			"RHI",
			"ImageWrapper",
			"Json"
		});
		// ImageWrapper encodes color PNG as RGBA. The sensor contract requires RGB3.
		AddEngineThirdPartyPrivateStaticDependencies(Target, "UElibPNG", "zlib");
		if (Target.Platform == UnrealTargetPlatform.Win64)
		{
			PublicSystemLibraries.Add("bcrypt.lib");
		}
	}
}
