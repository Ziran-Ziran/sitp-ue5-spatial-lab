#pragma once
#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "ContinuousSlamRoute.h"
#include "ContinuousSlamControlGameMode.generated.h"

class ACameraActor;
class UContinuousSlamRecorderComponent;
class FJsonObject;

/** Opt-in built-in primitive control, never a natural-scene/SLAM benchmark. */
UCLASS()
class GSVSLAM_API AContinuousSlamControlGameMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    AContinuousSlamControlGameMode();
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
private:
    UPROPERTY(Transient) TObjectPtr<ACameraActor> ControlCamera;
    UPROPERTY(Transient) TObjectPtr<UContinuousSlamRecorderComponent> Recorder;
    TSharedPtr<FJsonObject> Config;
    FString NewRoot;
    double BeginWall=0;
    double BeginSimulation=0;
    double RouteStartSimulation=0,WatchdogSeconds=30;
    FString RouteName;
    ContinuousSlam::ResearchRoute Route=ContinuousSlam::ResearchRoute::DevLoop;
    bool ResearchMode=false;
    bool Armed=false, Started=false, Exiting=false;
    bool BuildControlScene();
    bool ConfigureRoute();
    bool StartCapture();
    void Finish(uint8 Status);
};
